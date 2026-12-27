#include "base.hpp"
#include "pdf.hpp"
#include "render.hpp"
#include <cstdlib>
#include <cstring>
#include <string>

int main(int argc, char** argv) {
    if (argc < 5) {
        std::fprintf(stderr, "Usage: %s <file.pdf> <side_px> <prefix> <page> [page...]\n", argv[0]);
        return 1;
    }

    const char* pdf_path = argv[1];
    int side_px = std::atoi(argv[2]);
    const char* prefix = argv[3];
    if (side_px < 1) side_px = 1;

    orwink::event_engine();

    double t0 = orwink::now_sec();
    orwink::pdf::Document doc;
    std::string err;
    if (!doc.open(pdf_path, err)) {
        orwink::event_error("abrir", 0, err.c_str());
        return 1;
    }
    double t1 = orwink::now_sec();
    orwink::event_open(t1 - t0, doc.page_count());

    bool any_ok = false;
    for (int i = 4; i < argc; ++i) {
        int page_num = std::atoi(argv[i]);
        double tp0 = orwink::now_sec();
        auto res = orwink::render::render_page(doc, page_num, side_px);
        double tp1 = orwink::now_sec();

        if (!res.ok) {
            orwink::event_error("pagina", page_num, res.error.c_str());
            continue;
        }

        // Write PPM outside the measured render time (per pdf-arena protocol)
        std::string ppm_path = std::string(prefix) + "_p" + std::to_string(page_num) + ".ppm";
        if (!orwink::write_ppm(ppm_path, res.width, res.height, res.rgb.data())) {
            orwink::event_error("pagina", page_num, "failed to write PPM");
            continue;
        }
        orwink::event_page(page_num, tp1 - tp0, res.w_pt, res.h_pt, res.width, res.height);
        any_ok = true;
    }

    return any_ok ? 0 : 1;
}
