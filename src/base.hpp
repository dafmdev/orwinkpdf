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
#include <fcntl.h>
#include <functional>
#include <limits>
#include <memory>
#include <mutex>
#include <optional>
#include <span>
#include <string>
#include <string_view>
#include <sys/mman.h>
#include <sys/stat.h>
#include <thread>
#include <time.h>
#include <unistd.h>
#include <utility>
#include <vector>

namespace orwink {

inline constexpr const char* ENGINE_NAME = "OrwinkPDF";
inline constexpr const char* ENGINE_VERSION = "0.1.1";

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

inline uint8_t quantize_u8(float v) noexcept {
    if (!(v > 0.0f)) return 0;
    if (v >= 1.0f) return 255;
    int q = static_cast<int>(std::floor(v * 255.0f + 0.5f));
    return static_cast<uint8_t>(q < 0 ? 0 : (q > 255 ? 255 : q));
}

inline float clamp01(float v) noexcept {
    return v < 0.0f ? 0.0f : (v > 1.0f ? 1.0f : v);
}

inline double clamp01d(double v) noexcept {
    return v < 0.0 ? 0.0 : (v > 1.0 ? 1.0 : v);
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
    std::span<const uint8_t> span() const noexcept { return {data_, size_}; }

private:
    const uint8_t* data_ = nullptr;
    size_t size_ = 0;
    int fd_ = -1;
};

// Persistent thread pool with nested-parallelism safety (nested calls execute inline)
class ThreadPool {
public:
    static ThreadPool& global() {
        static ThreadPool pool;
        return pool;
    }

    size_t num_threads() const noexcept { return nthreads_; }

    template <typename Fn>
    void parallel_for(size_t count, Fn&& fn) {
        if (count == 0) return;
        if (count == 1 || nthreads_ <= 1 || in_worker_) {
            for (size_t i = 0; i < count; ++i) fn(i);
            return;
        }
        size_t workers = std::min(nthreads_, count);
        std::atomic<size_t> next_idx{0};
        std::atomic<size_t> remaining{workers};
        std::mutex done_mtx;
        std::condition_variable done_cv;

        auto task = [&]() {
            bool prev = in_worker_;
            in_worker_ = true;
            for (;;) {
                size_t i = next_idx.fetch_add(1, std::memory_order_relaxed);
                if (i >= count) break;
                fn(i);
            }
            in_worker_ = prev;
            if (remaining.fetch_sub(1, std::memory_order_acq_rel) == 1) {
                std::lock_guard<std::mutex> lk(done_mtx);
                done_cv.notify_one();
            }
        };

        // Submit workers - 1 jobs to pool, run 1 on calling thread
        {
            std::lock_guard<std::mutex> lk(mtx_);
            for (size_t w = 1; w < workers; ++w) {
                jobs_.push_back(task);
            }
        }
        cv_.notify_all();

        // Help from caller thread
        task();

        // Wait for all workers to finish
        std::unique_lock<std::mutex> lk(done_mtx);
        done_cv.wait(lk, [&]() { return remaining.load(std::memory_order_acquire) == 0; });
    }

private:
    ThreadPool() {
        unsigned hw = std::thread::hardware_concurrency();
        if (hw == 0) hw = 1;
        const char* env = std::getenv("ORWINK_THREADS");
        if (!env) env = std::getenv("FTLC_THREADS");
        if (env && *env) {
            int n = std::atoi(env);
            if (n >= 1 && n <= 256) hw = static_cast<unsigned>(n);
        }
        nthreads_ = hw;
        if (nthreads_ > 1) {
            threads_.reserve(nthreads_ - 1);
            for (size_t i = 1; i < nthreads_; ++i) {
                threads_.emplace_back([this]() { worker_loop(); });
            }
        }
    }

    ~ThreadPool() {
        {
            std::lock_guard<std::mutex> lk(mtx_);
            stop_ = true;
        }
        cv_.notify_all();
        for (auto& t : threads_) {
            if (t.joinable()) t.join();
        }
    }

    void worker_loop() {
        for (;;) {
            std::function<void()> job;
            {
                std::unique_lock<std::mutex> lk(mtx_);
                cv_.wait(lk, [this]() { return stop_ || !jobs_.empty(); });
                if (stop_ && jobs_.empty()) return;
                job = std::move(jobs_.back());
                jobs_.pop_back();
            }
            job();
        }
    }

    size_t nthreads_ = 1;
    std::vector<std::thread> threads_;
    std::vector<std::function<void()>> jobs_;
    std::mutex mtx_;
    std::condition_variable cv_;
    bool stop_ = false;
    static inline thread_local bool in_worker_ = false;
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
    FILE* f = std::fopen(path.c_str(), "wb");
    if (!f) return false;
    std::fprintf(f, "P6\n%d %d\n255\n", w, h);
    size_t total = static_cast<size_t>(w) * static_cast<size_t>(h) * 3;
    bool ok = (std::fwrite(rgb, 1, total, f) == total);
    std::fclose(f);
    return ok;
}

} // namespace orwink
