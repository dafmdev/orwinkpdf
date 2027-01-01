#pragma once

#include <algorithm>
#include <atomic>
#include <cerrno>
#include <cmath>
#include <condition_variable>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <exception>
#include <fcntl.h>
#include <functional>
#include <limits>
#include <memory>
#include <mutex>
#include <new>
#include <optional>
#include <span>
#include <string>
#include <string_view>
#include <sys/mman.h>
#include <sys/stat.h>
#include <sys/uio.h>
#include <thread>
#include <time.h>
#include <type_traits>
#include <unistd.h>
#include <utility>
#include <vector>
#if defined(__APPLE__)
#include <pthread.h>
#include <pthread/qos.h>
#include <sys/sysctl.h>
#endif
#if defined(__x86_64__) || defined(_M_X64) || defined(__i386__)
#include <immintrin.h>
#endif

namespace orwink {

inline constexpr const char* ENGINE_NAME = "OrwinkPDF";
inline constexpr const char* ENGINE_VERSION = "0.3.0";

inline void cpu_relax() noexcept {
#if defined(__x86_64__) || defined(_M_X64) || defined(__i386__)
    _mm_pause();
#elif defined(__aarch64__) || defined(__arm64__)
    asm volatile("isb" ::: "memory");
#else
    std::this_thread::yield();
#endif
}

inline void boost_thread_qos() noexcept {
#if defined(__APPLE__)
    pthread_set_qos_class_self_np(QOS_CLASS_USER_INTERACTIVE, 0);
#endif
}

// Monotonic wall clock in seconds
inline double now_sec() noexcept {
    struct timespec t;
    clock_gettime(CLOCK_MONOTONIC, &t);
    return static_cast<double>(t.tv_sec) + static_cast<double>(t.tv_nsec) * 1e-9;
}

// IEEE-754 f64 geometry
struct Vec2 {
    double x = 0.0;
    double y = 0.0;

    constexpr Vec2 operator+(Vec2 o) const noexcept { return {x + o.x, y + o.y}; }
    constexpr Vec2 operator-(Vec2 o) const noexcept { return {x - o.x, y - o.y}; }
    constexpr Vec2 operator*(double s) const noexcept { return {x * s, y * s}; }
    constexpr double dot(Vec2 o) const noexcept { return x * o.x + y * o.y; }
    constexpr double cross(Vec2 o) const noexcept { return x * o.y - y * o.x; }
    double len2() const noexcept { return x * x + y * y; }
    double len() const noexcept { return std::hypot(x, y); }
};

struct Rect {
    double x0 = 0.0, y0 = 0.0, x1 = 0.0, y1 = 0.0;

    static constexpr Rect empty() noexcept {
        constexpr double inf = std::numeric_limits<double>::infinity();
        return {inf, inf, -inf, -inf};
    }
    static constexpr Rect infinite() noexcept {
        constexpr double inf = std::numeric_limits<double>::infinity();
        return {-inf, -inf, inf, inf};
    }
    constexpr bool is_empty() const noexcept { return !(x0 < x1 && y0 < y1); }
    constexpr double width() const noexcept { return x1 > x0 ? x1 - x0 : 0.0; }
    constexpr double height() const noexcept { return y1 > y0 ? y1 - y0 : 0.0; }

    constexpr Rect normalized() const noexcept {
        return {x0 < x1 ? x0 : x1, y0 < y1 ? y0 : y1, x0 < x1 ? x1 : x0, y0 < y1 ? y1 : y0};
    }
    constexpr void include(double x, double y) noexcept {
        if (x < x0) x0 = x;
        if (y < y0) y0 = y;
        if (x > x1) x1 = x;
        if (y > y1) y1 = y;
    }
    constexpr void include(Vec2 p) noexcept { include(p.x, p.y); }
    constexpr void include(const Rect& r) noexcept {
        if (r.x0 < x0) x0 = r.x0;
        if (r.y0 < y0) y0 = r.y0;
        if (r.x1 > x1) x1 = r.x1;
        if (r.y1 > y1) y1 = r.y1;
    }
    constexpr Rect intersect(const Rect& o) const noexcept {
        return {x0 > o.x0 ? x0 : o.x0, y0 > o.y0 ? y0 : o.y0,
                x1 < o.x1 ? x1 : o.x1, y1 < o.y1 ? y1 : o.y1};
    }
    constexpr bool overlaps(const Rect& o) const noexcept {
        return x0 < o.x1 && x1 > o.x0 && y0 < o.y1 && y1 > o.y0;
    }
};

// PDF 2D Affine Matrix: [a b 0; c d 0; e f 1]
// Row-vector convention: [x' y' 1] = [x y 1] * M
// x' = a*x + c*y + e
// y' = b*x + d*y + f
struct Mat {
    double a = 1.0, b = 0.0, c = 0.0, d = 1.0, e = 0.0, f = 0.0;

    static constexpr Mat identity() noexcept { return {1, 0, 0, 1, 0, 0}; }
    static constexpr Mat translate(double tx, double ty) noexcept { return {1, 0, 0, 1, tx, ty}; }
    static constexpr Mat scale(double sx, double sy) noexcept { return {sx, 0, 0, sy, 0, 0}; }

    constexpr Vec2 apply(double x, double y) const noexcept {
        return {a * x + c * y + e, b * x + d * y + f};
    }
    constexpr Vec2 apply(Vec2 p) const noexcept { return apply(p.x, p.y); }
    constexpr Vec2 apply_vec(double x, double y) const noexcept {
        return {a * x + c * y, b * x + d * y};
    }

    // PDF concat: `m.concat(ctm)` computes M * CTM (apply m first, then ctm)
    constexpr Mat concat(const Mat& next) const noexcept {
        return {
            a * next.a + b * next.c,
            a * next.b + b * next.d,
            c * next.a + d * next.c,
            c * next.b + d * next.d,
            e * next.a + f * next.c + next.e,
            e * next.b + f * next.d + next.f
        };
    }

    constexpr double det() const noexcept { return a * d - b * c; }

    bool invert(Mat& out) const noexcept {
        double dt = det();
        if (!std::isfinite(dt) || std::abs(dt) < 1e-30) return false;
        double inv = 1.0 / dt;
        out.a = d * inv;
        out.b = -b * inv;
        out.c = -c * inv;
        out.d = a * inv;
        out.e = (c * f - d * e) * inv;
        out.f = (b * e - a * f) * inv;
        return std::isfinite(out.a) && std::isfinite(out.b) && std::isfinite(out.c) &&
               std::isfinite(out.d) && std::isfinite(out.e) && std::isfinite(out.f);
    }

    Rect map_rect(const Rect& r) const noexcept {
        if (r.is_empty()) return Rect::empty();
        Rect out = Rect::empty();
        out.include(apply(r.x0, r.y0));
        out.include(apply(r.x1, r.y0));
        out.include(apply(r.x0, r.y1));
        out.include(apply(r.x1, r.y1));
        return out;
    }

    double max_scale() const noexcept {
        double s1 = std::hypot(a, b);
        double s2 = std::hypot(c, d);
        return s1 > s2 ? s1 : s2;
    }

    bool is_finite() const noexcept {
        return std::isfinite(a) && std::isfinite(b) && std::isfinite(c) &&
               std::isfinite(d) && std::isfinite(e) && std::isfinite(f);
    }
};

// Straight (unpremultiplied) RGB/RGBA color in [0, 1]
struct RGBA {
    float r = 0.0f, g = 0.0f, b = 0.0f, a = 1.0f;

    static constexpr RGBA black() noexcept { return {0, 0, 0, 1}; }
    static constexpr RGBA white() noexcept { return {1, 1, 1, 1}; }
    static constexpr RGBA transparent() noexcept { return {0, 0, 0, 0}; }
};

// Premultiplied f32 RGBA color for exact compositing
struct PremulRGBA {
    float r = 0.0f, g = 0.0f, b = 0.0f, a = 0.0f;

    static constexpr PremulRGBA from_straight(float r, float g, float b, float a) noexcept {
        return {r * a, g * a, b * a, a};
    }
    static constexpr PremulRGBA from_straight(RGBA c) noexcept {
        return {c.r * c.a, c.g * c.a, c.b * c.a, c.a};
    }
    static constexpr PremulRGBA opaque_rgb(float r, float g, float b) noexcept {
        return {r, g, b, 1.0f};
    }
    static constexpr PremulRGBA white() noexcept { return {1.0f, 1.0f, 1.0f, 1.0f}; }
    static constexpr PremulRGBA clear() noexcept { return {0.0f, 0.0f, 0.0f, 0.0f}; }
};

// Standard-compliant default-init-eliding allocator for trivially copyable bulk pixel buffers:
// lets std::vector::resize() allocate via mmap() without single-threaded zero-faulting,
// so ThreadPool::parallel_for can fault & initialize 4K surfaces across all CPU cores in parallel!
template <typename T>
struct NoInitAlloc {
    static_assert(std::is_trivially_copyable_v<T> && alignof(T) <= alignof(std::max_align_t),
                  "NoInitAlloc requires trivially copyable types with fundamental alignment");
    using value_type = T;
    NoInitAlloc() noexcept = default;
    template <typename U> NoInitAlloc(const NoInitAlloc<U>&) noexcept {}
    T* allocate(size_t n) {
        if (n == 0) return nullptr;
        if (n > static_cast<size_t>(-1) / sizeof(T)) throw std::bad_alloc();
        size_t bytes = n * sizeof(T);
        // For >= 1 MB bulk buffers, calloc() yields OS demand-zero mmap pages in O(1) with zero upfront faults!
        void* p = (bytes >= 1024ULL * 1024ULL) ? std::calloc(n, sizeof(T)) : std::malloc(bytes);
        if (!p) throw std::bad_alloc();
        return static_cast<T*>(p);
    }
    void deallocate(T* p, size_t) noexcept { std::free(p); }
    template <typename U> void construct(U*) noexcept {}
    template <typename U, typename... Args> void construct(U* p, Args&&... args) {
        ::new (static_cast<void*>(p)) U(std::forward<Args>(args)...);
    }
    template <typename U> bool operator==(const NoInitAlloc<U>&) const noexcept { return true; }
};

using PixelVec = std::vector<PremulRGBA, NoInitAlloc<PremulRGBA>>;
using ByteVec = std::vector<uint8_t, NoInitAlloc<uint8_t>>;

inline uint8_t quantize_u8(float v) noexcept {
    if (!(v > 0.0f)) return 0;
    if (v >= 1.0f) return 255;
    int q = static_cast<int>(std::floor(v * 255.0f + 0.5f));
    return static_cast<uint8_t>(q < 0 ? 0 : (q > 255 ? 255 : q));
}

inline float clamp01(float v) noexcept {
    return !(v > 0.0f) ? 0.0f : (v > 1.0f ? 1.0f : v);
}

inline double clamp01d(double v) noexcept {
    return !(v > 0.0) ? 0.0 : (v > 1.0 ? 1.0 : v);
}

// Memory & work budget to prevent OOM / hangs on hostile PDFs
struct Budget {
    std::atomic<int64_t> mem_used{0};
    int64_t mem_limit = 768LL * 1024 * 1024; // 768 MB soft cap
    std::atomic<int64_t> ops_used{0};
    int64_t ops_limit = 600'000'000LL;
    double deadline_sec = 0.0; // 0 = no deadline

    bool check_time() const noexcept {
        if (deadline_sec <= 0.0) return true;
        return now_sec() < deadline_sec;
    }

    bool charge_mem(int64_t bytes) noexcept {
        if (bytes < 0) return false;
        int64_t prev = mem_used.fetch_add(bytes, std::memory_order_relaxed);
        if (prev + bytes > mem_limit) {
            mem_used.fetch_sub(bytes, std::memory_order_relaxed);
            return false;
        }
        return true;
    }

    void release_mem(int64_t bytes) noexcept {
        mem_used.fetch_sub(bytes, std::memory_order_relaxed);
    }

    bool charge_ops(int64_t n = 1) noexcept {
        int64_t v = ops_used.fetch_add(n, std::memory_order_relaxed) + n;
        return v <= ops_limit;
    }
};

// Zero-copy mmap file wrapper
class MappedFile {
public:
    MappedFile() = default;
    ~MappedFile() { close(); }
    MappedFile(const MappedFile&) = delete;
    MappedFile& operator=(const MappedFile&) = delete;
    MappedFile(MappedFile&& o) noexcept : data_(o.data_), size_(o.size_), fd_(o.fd_) {
        o.data_ = nullptr;
        o.size_ = 0;
        o.fd_ = -1;
    }

    bool open(const char* path, std::string& err) {
        close();
        fd_ = ::open(path, O_RDONLY);
        if (fd_ < 0) {
            err = std::string("cannot open file: ") + std::strerror(errno);
            return false;
        }
        struct stat st;
        if (::fstat(fd_, &st) != 0) {
            err = std::string("fstat failed: ") + std::strerror(errno);
            close();
            return false;
        }
        if (st.st_size < 0) {
            err = "negative file size";
            close();
            return false;
        }
        size_ = static_cast<size_t>(st.st_size);
        if (size_ == 0) {
            static const uint8_t dummy = 0;
            data_ = &dummy;
            return true;
        }
        void* p = ::mmap(nullptr, size_, PROT_READ, MAP_PRIVATE, fd_, 0);
        if (p == MAP_FAILED) {
            err = std::string("mmap failed: ") + std::strerror(errno);
            close();
            return false;
        }
        data_ = static_cast<const uint8_t*>(p);
        return true;
    }

    void close() noexcept {
        if (data_ && size_ > 0) {
            ::munmap(const_cast<uint8_t*>(data_), size_);
        }
        data_ = nullptr;
        size_ = 0;
        if (fd_ >= 0) {
            ::close(fd_);
            fd_ = -1;
        }
    }

    const uint8_t* data() const noexcept { return data_; }
    size_t size() const noexcept { return size_; }
    int fd() const noexcept { return fd_; }
    std::span<const uint8_t> span() const noexcept { return {data_, size_}; }

    // Evict already-consumed file-backed pages from process RSS (works on BOTH Linux and macOS Darwin!)
    void release_pages(size_t byte_begin, size_t byte_end) const noexcept {
        if (!data_ || size_ == 0 || fd_ < 0 || byte_end <= byte_begin) return;
        if (byte_end > size_) byte_end = size_;
        static const size_t pg = []() noexcept -> size_t {
            long ps = ::sysconf(_SC_PAGESIZE);
            return (ps > 0) ? static_cast<size_t>(ps) : 4096ULL;
        }();
        size_t p0 = (byte_begin + pg - 1) & ~(pg - 1);
        size_t p1 = byte_end & ~(pg - 1);
        if (p1 <= p0) return;
        void* addr = const_cast<uint8_t*>(data_ + p0);
        size_t len = p1 - p0;
#if defined(__APPLE__)
        // On Darwin/macOS, MADV_DONTNEED does not drop file-backed RSS; re-mapping MAP_FIXED drops resident pages cleanly.
        (void)::mmap(addr, len, PROT_READ, MAP_PRIVATE | MAP_FIXED, fd_, static_cast<off_t>(p0));
#else
        (void)::madvise(addr, len, MADV_DONTNEED);
#endif
    }

private:
    const uint8_t* data_ = nullptr;
    size_t size_ = 0;
    int fd_ = -1;
};

// Persistent nested-work-sharing thread pool with 40 us spin-wait and P-core/E-core awareness.
// Safe against stack-lifetime UAF (all job synchronization lives in shared_ptr<Job>) and deadlock-free under nesting.
class ThreadPool {
public:
    static ThreadPool& global() {
        static ThreadPool pool;
        return pool;
    }

    size_t num_threads() const noexcept { return nthreads_; }
    size_t fast_threads() const noexcept { return fast_threads_; }

    template <typename Fn>
    void parallel_for(size_t count, Fn&& fn) {
        if (count == 0) return;
        if (count == 1 || nthreads_ <= 1) {
            for (size_t i = 0; i < count; ++i) fn(i);
            return;
        }
        // Decide whether to wake only fast (P-) cores or all cores
        const bool wake_all = (count >= fast_threads_ * 4);
        const size_t max_workers = wake_all ? nthreads_ : fast_threads_;
        if (max_workers <= 1) {
            for (size_t i = 0; i < count; ++i) fn(i);
            return;
        }

        auto job = std::make_shared<Job>();
        job->count = count;
        job->allow_slow = wake_all;
        job->fn_ptr = &fn;
        job->trampoline = [](void* p, size_t idx) {
            (*static_cast<std::remove_reference_t<Fn>*>(p))(idx);
        };
        job->active.store(1, std::memory_order_relaxed); // caller itself

        {
            std::lock_guard<std::mutex> lk(mtx_);
            live_.push_back(job);
            epoch_.fetch_add(1, std::memory_order_release);
        }
        cv_.notify_all();

        // Caller helps drain ONLY its own job (guarantees deadlock-free nested parallelism!)
        drain_job(*job);

        // Detach from live_ so no new workers enter this completed job
        {
            std::lock_guard<std::mutex> lk(mtx_);
            auto it = std::find(live_.begin(), live_.end(), job);
            if (it != live_.end()) live_.erase(it);
        }

        // Release caller's active count and wait for any workers currently executing an item of this job
        if (job->active.fetch_sub(1, std::memory_order_acq_rel) > 1) {
            // Short spin-wait (40 us) before blocking on job->done_cv (which lives inside heap-allocated shared_ptr<Job>!)
            const double t_end = now_sec() + 40e-6;
            while (job->active.load(std::memory_order_acquire) > 0) {
                for (int s = 0; s < 16; ++s) cpu_relax();
                if (now_sec() >= t_end) break;
            }
            if (job->active.load(std::memory_order_acquire) > 0) {
                std::unique_lock<std::mutex> lk(job->done_mtx);
                job->done_cv.wait(lk, [&]() { return job->active.load(std::memory_order_acquire) == 0; });
            }
        }
        // Re-throw first exception captured on any worker thread if any
        if (job->exc) std::rethrow_exception(job->exc);
    }

private:
    struct Job {
#ifdef __APPLE__
        alignas(128) std::atomic<size_t> next{0};
        alignas(128) std::atomic<size_t> active{0};
#else
        alignas(64) std::atomic<size_t> next{0};
        alignas(64) std::atomic<size_t> active{0};
#endif
        size_t count = 0;
        bool allow_slow = false;
        void* fn_ptr = nullptr;
        void (*trampoline)(void*, size_t) = nullptr;
        std::mutex done_mtx;
        std::condition_variable done_cv;
        std::mutex exc_mtx;
        std::exception_ptr exc;
    };

    static void drain_job(Job& job) noexcept {
        for (;;) {
            size_t i = job.next.fetch_add(1, std::memory_order_relaxed);
            if (i >= job.count) break;
            try {
                job.trampoline(job.fn_ptr, i);
            } catch (...) {
                std::lock_guard<std::mutex> lk(job.exc_mtx);
                if (!job.exc) job.exc = std::current_exception();
                // Stop claiming further items on exception
                job.next.store(job.count, std::memory_order_relaxed);
                break;
            }
        }
    }

    ThreadPool() {
        boost_thread_qos();
        unsigned hw = std::thread::hardware_concurrency();
        if (hw == 0) hw = 1;
        unsigned fast = hw;
#if defined(__APPLE__)
        int pcores = 0;
        size_t plen = sizeof(pcores);
        if (::sysctlbyname("hw.perflevel0.logicalcpu", &pcores, &plen, nullptr, 0) == 0 && pcores >= 1) {
            fast = static_cast<unsigned>(pcores);
        }
#endif
        const char* env = std::getenv("ORWINK_THREADS");
        if (!env) env = std::getenv("FTLC_THREADS");
        if (env && *env) {
            int n = std::atoi(env);
            if (n >= 1 && n <= 256) {
                hw = static_cast<unsigned>(n);
                fast = std::min(fast, hw);
            }
        }
        nthreads_ = hw;
        fast_threads_ = std::max<size_t>(1, std::min<size_t>(fast, hw));
        if (nthreads_ > 1) {
#if defined(__APPLE__)
            // macOS secondary threads default to a tiny 512 KB stack; allocate 4 MB + User-Interactive QoS!
            pthreads_.reserve(nthreads_ - 1);
            pthread_attr_t attr;
            pthread_attr_init(&attr);
            pthread_attr_setstacksize(&attr, 4ULL * 1024 * 1024);
            pthread_attr_set_qos_class_np(&attr, QOS_CLASS_USER_INTERACTIVE, 0);
            for (size_t i = 1; i < nthreads_; ++i) {
                auto* arg = new WorkerArg{this, i < fast_threads_};
                pthread_t tid{};
                if (pthread_create(&tid, &attr, &ThreadPool::pthread_entry, arg) == 0) {
                    pthreads_.push_back(tid);
                } else {
                    delete arg;
                }
            }
            pthread_attr_destroy(&attr);
#else
            threads_.reserve(nthreads_ - 1);
            for (size_t i = 1; i < nthreads_; ++i) {
                bool is_fast = (i < fast_threads_);
                threads_.emplace_back([this, is_fast]() { worker_loop(is_fast); });
            }
#endif
        }
    }

    ~ThreadPool() {
        {
            std::lock_guard<std::mutex> lk(mtx_);
            stop_ = true;
            epoch_.fetch_add(1, std::memory_order_release);
        }
        cv_.notify_all();
#if defined(__APPLE__)
        for (pthread_t tid : pthreads_) {
            pthread_join(tid, nullptr);
        }
#else
        for (auto& t : threads_) {
            if (t.joinable()) t.join();
        }
#endif
    }

#if defined(__APPLE__)
    struct WorkerArg { ThreadPool* self; bool is_fast; };
    static void* pthread_entry(void* p) {
        auto* arg = static_cast<WorkerArg*>(p);
        ThreadPool* self = arg->self;
        bool is_fast = arg->is_fast;
        delete arg;
        self->worker_loop(is_fast);
        return nullptr;
    }
#endif

    std::shared_ptr<Job> claim_job(bool is_fast) {
        std::lock_guard<std::mutex> lk(mtx_);
        // FIFO oldest-first: outer coarse jobs get workers first, then inner nested jobs!
        for (auto& j : live_) {
            if (!is_fast && !j->allow_slow) continue;
            if (j->next.load(std::memory_order_relaxed) < j->count) {
                j->active.fetch_add(1, std::memory_order_acq_rel);
                return j;
            }
        }
        return nullptr;
    }

    void worker_loop(bool is_fast) {
        boost_thread_qos();
        uint64_t seen_epoch = 0;
        for (;;) {
            if (auto job = claim_job(is_fast)) {
                drain_job(*job);
                // Safe notification: job is held alive by shared_ptr until AFTER lock + notify_one()!
                if (job->active.fetch_sub(1, std::memory_order_acq_rel) == 1) {
                    std::lock_guard<std::mutex> lk(job->done_mtx);
                    job->done_cv.notify_one();
                }
                continue;
            }
            // Spin-wait 40 us before sleeping on Condvar (eliminates OS wakeup latency on rapid dispatches!)
            const double t_end = now_sec() + 40e-6;
            bool woke = false;
            while (now_sec() < t_end) {
                if (epoch_.load(std::memory_order_acquire) != seen_epoch) {
                    seen_epoch = epoch_.load(std::memory_order_acquire);
                    woke = true;
                    break;
                }
                for (int s = 0; s < 16; ++s) cpu_relax();
            }
            if (woke) continue;

            std::unique_lock<std::mutex> lk(mtx_);
            cv_.wait(lk, [&]() {
                if (stop_) return true;
                for (const auto& j : live_) {
                    if (!is_fast && !j->allow_slow) continue;
                    if (j->next.load(std::memory_order_relaxed) < j->count) return true;
                }
                return false;
            });
            seen_epoch = epoch_.load(std::memory_order_acquire);
            if (stop_) {
                bool has_work = false;
                for (const auto& j : live_) {
                    if (!is_fast && !j->allow_slow) continue;
                    if (j->next.load(std::memory_order_relaxed) < j->count) { has_work = true; break; }
                }
                if (!has_work) return;
            }
        }
    }

    size_t nthreads_ = 1;
    size_t fast_threads_ = 1;
#if defined(__APPLE__)
    std::vector<pthread_t> pthreads_;
#else
    std::vector<std::thread> threads_;
#endif
    std::vector<std::shared_ptr<Job>> live_;
    std::mutex mtx_;
    std::condition_variable cv_;
    alignas(64) std::atomic<uint64_t> epoch_{0};
    bool stop_ = false;
};

// Arena CLI JSON protocol helpers (matches pdf-arena medir/adaptadores/comun.h)
inline void json_write_str(const char* s) {
    std::putchar('"');
    for (; s && *s; ++s) {
        unsigned char c = static_cast<unsigned char>(*s);
        if (c == '"' || c == '\\') {
            std::putchar('\\');
            std::putchar(c);
        } else if (c < 0x20) {
            std::printf("\\u%04x", c);
        } else {
            std::putchar(c);
        }
    }
    std::putchar('"');
}

inline void event_engine() {
    std::printf("{\"paso\":\"motor\",\"nombre\":");
    json_write_str(ENGINE_NAME);
    std::printf(",\"version\":");
    json_write_str(ENGINE_VERSION);
    std::printf("}\n");
    std::fflush(stdout);
}

inline void event_error(const char* step, int page_num, const char* msg) {
    std::printf("{\"paso\":\"%s\"", step);
    if (page_num > 0) std::printf(",\"n\":%d", page_num);
    std::printf(",\"error\":");
    json_write_str(msg);
    std::printf("}\n");
    std::fflush(stdout);
}

inline void event_open(double sec, int pages) {
    std::printf("{\"paso\":\"abrir\",\"s\":%.6f,\"paginas\":%d}\n", sec, pages);
    std::fflush(stdout);
}

inline void event_page(int n, double sec, double wpt, double hpt, int wpx, int hpx) {
    std::printf("{\"paso\":\"pagina\",\"n\":%d,\"s\":%.6f,\"pt\":[%.3f,%.3f],\"px\":[%d,%d]}\n",
                n, sec, wpt, hpt, wpx, hpx);
    std::fflush(stdout);
}

inline void fit_dimensions(double w, double h, int side, int& wpx, int& hpx) noexcept {
    if (!(w > 0.0) || !(h > 0.0) || !std::isfinite(w) || !std::isfinite(h)) {
        wpx = hpx = side > 0 ? side : 1;
        return;
    }
    if (w >= h) {
        wpx = side;
        hpx = static_cast<int>(side * h / w + 0.5);
    } else {
        hpx = side;
        wpx = static_cast<int>(side * w / h + 0.5);
    }
    if (wpx < 1) wpx = 1;
    if (hpx < 1) hpx = 1;
}

inline bool write_ppm(const std::string& path, int w, int h, const uint8_t* rgb) {
    int fd = ::open(path.c_str(), O_WRONLY | O_CREAT | O_TRUNC, 0644);
    if (fd < 0) return false;
    char hdr[64];
    int hlen = std::snprintf(hdr, sizeof(hdr), "P6\n%d %d\n255\n", w, h);
    if (hlen <= 0) { ::close(fd); return false; }
    size_t total = static_cast<size_t>(w) * static_cast<size_t>(h) * 3;
    struct iovec iov[2];
    iov[0].iov_base = hdr;
    iov[0].iov_len = static_cast<size_t>(hlen);
    iov[1].iov_base = const_cast<uint8_t*>(rgb);
    iov[1].iov_len = total;
    size_t want = static_cast<size_t>(hlen) + total;
    size_t written = 0;
    int idx = 0;
    while (written < want) {
        // macOS Darwin writev() returns EINVAL if total iov_len exceeds INT_MAX; clamp per call to <= 1 GiB
        struct iovec cur[2];
        int cnt = 0;
        size_t rem_call = 1024ULL * 1024ULL * 1024ULL;
        for (int k = idx; k < 2 && rem_call > 0; ++k) {
            size_t take = std::min(iov[k].iov_len, rem_call);
            cur[cnt].iov_base = iov[k].iov_base;
            cur[cnt].iov_len = take;
            rem_call -= take;
            ++cnt;
        }
        ssize_t n = ::writev(fd, cur, cnt);
        if (n < 0) {
            if (errno == EINTR) continue;
            ::close(fd);
            return false;
        }
        if (n == 0) { ::close(fd); return false; }
        size_t un = static_cast<size_t>(n);
        written += un;
        while (idx < 2 && un > 0) {
            if (un >= iov[idx].iov_len) {
                un -= iov[idx].iov_len;
                ++idx;
            } else {
                iov[idx].iov_base = static_cast<uint8_t*>(iov[idx].iov_base) + un;
                iov[idx].iov_len -= un;
                un = 0;
            }
        }
    }
    ::close(fd);
    return true;
}

} // namespace orwink
