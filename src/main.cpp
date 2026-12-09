#include <SDL2/SDL.h>
#include "world.h"
#include <cstdio>
#include <cstring>
#include <cstdlib>
#include <string>
#include <vector>
#include <algorithm>
#include <cctype>

struct Glyph {
    char c;
    unsigned char rows[5];
};

static const Glyph FONT[] = {
    {'A',{0b111,0b101,0b111,0b101,0b101}}, {'B',{0b110,0b101,0b110,0b101,0b110}},
    {'C',{0b111,0b100,0b100,0b100,0b111}}, {'D',{0b110,0b101,0b101,0b101,0b110}},
    {'E',{0b111,0b100,0b111,0b100,0b111}}, {'F',{0b111,0b100,0b111,0b100,0b100}},
    {'G',{0b111,0b100,0b101,0b101,0b111}}, {'H',{0b101,0b101,0b111,0b101,0b101}},
    {'I',{0b111,0b010,0b010,0b010,0b111}}, {'J',{0b001,0b001,0b001,0b101,0b111}},
    {'K',{0b101,0b101,0b110,0b101,0b101}}, {'L',{0b100,0b100,0b100,0b100,0b111}},
    {'M',{0b101,0b111,0b111,0b101,0b101}}, {'N',{0b110,0b101,0b101,0b101,0b101}},
    {'O',{0b111,0b101,0b101,0b101,0b111}}, {'P',{0b111,0b101,0b111,0b100,0b100}},
    {'Q',{0b111,0b101,0b101,0b111,0b001}}, {'R',{0b111,0b101,0b111,0b110,0b101}},
    {'S',{0b111,0b100,0b111,0b001,0b111}}, {'T',{0b111,0b010,0b010,0b010,0b010}},
    {'U',{0b101,0b101,0b101,0b101,0b111}}, {'V',{0b101,0b101,0b101,0b101,0b010}},
    {'W',{0b101,0b101,0b111,0b111,0b101}}, {'X',{0b101,0b101,0b010,0b101,0b101}},
    {'Y',{0b101,0b101,0b010,0b010,0b010}}, {'Z',{0b111,0b001,0b010,0b100,0b111}},
    {'0',{0b111,0b101,0b101,0b101,0b111}}, {'1',{0b010,0b110,0b010,0b010,0b111}},
    {'2',{0b111,0b001,0b111,0b100,0b111}}, {'3',{0b111,0b001,0b111,0b001,0b111}},
    {'4',{0b101,0b101,0b111,0b001,0b001}}, {'5',{0b111,0b100,0b111,0b001,0b111}},
    {'6',{0b111,0b100,0b111,0b101,0b111}}, {'7',{0b111,0b001,0b001,0b001,0b001}},
    {'8',{0b111,0b101,0b111,0b101,0b111}}, {'9',{0b111,0b101,0b111,0b001,0b111}},
    {' ',{0b000,0b000,0b000,0b000,0b000}}, {'.',{0b000,0b000,0b000,0b000,0b010}},
    {':',{0b000,0b010,0b000,0b010,0b000}}, {'/',{0b001,0b001,0b010,0b100,0b100}},
    {'-',{0b000,0b000,0b111,0b000,0b000}}, {'%',{0b101,0b001,0b010,0b100,0b101}},
    {'(',{0b010,0b100,0b100,0b100,0b010}}, {')',{0b010,0b001,0b001,0b001,0b010}},
    {'+',{0b000,0b010,0b111,0b010,0b000}}, {',',{0b000,0b000,0b000,0b010,0b100}},
};

static void drawText(SDL_Renderer* r, int x, int y, int scale, const std::string& s)
{
    int cx = x;
    for (char ch : s) {
        char up = (char)toupper((unsigned char)ch);
        const Glyph* g = nullptr;
        for (const Glyph& f : FONT) {
            if (f.c == up) { g = &f; break; }
        }
        if (g) {
            for (int row = 0; row < 5; ++row) {
                for (int col = 0; col < 3; ++col) {
                    if (g->rows[row] & (1 << (2 - col))) {
                        SDL_Rect px{ cx + col * scale, y + row * scale, scale, scale };
                        SDL_RenderFillRect(r, &px);
                    }
                }
            }
        }
        cx += 4 * scale;
    }
}

static void fillCircle(SDL_Renderer* r, int cx, int cy, int rad)
{
    for (int dy = -rad; dy <= rad; ++dy) {
        int dx = (int)std::sqrt((double)(rad * rad - dy * dy));
        SDL_RenderDrawLine(r, cx - dx, cy + dy, cx + dx, cy + dy);
    }
}

static const char* modeName(Mode m)
{
    switch (m) {
        case Mode::Discrete: return "DISCRETE 60HZ";
        case Mode::CCD: return "CCD 60HZ";
        default: return "MULTIRATE 60/240HZ";
    }
}

static std::string fmt(double v, int prec)
{
    char buf[64];
    snprintf(buf, sizeof(buf), "%.*f", prec, v);
    return std::string(buf);
}

static void render(SDL_Renderer* ren, const World& w, double msAvg, int frame)
{
    SDL_SetRenderDrawColor(ren, 18, 18, 24, 255);
    SDL_RenderClear(ren);

    for (const Body& b : w.bodies) {
        if (b.shape == Shape::AABB) {
            SDL_SetRenderDrawColor(ren, 110, 115, 130, 255);
            SDL_Rect rc{ (int)(b.pos.x - b.half.x), (int)(b.pos.y - b.half.y),
                         (int)(b.half.x * 2), (int)(b.half.y * 2) };
            SDL_RenderFillRect(ren, &rc);
        } else if (b.group == Group::Fast) {
            if (b.tunneled) SDL_SetRenderDrawColor(ren, 255, 70, 70, 255);
            else SDL_SetRenderDrawColor(ren, 255, 200, 40, 255);
            fillCircle(ren, (int)b.pos.x, (int)b.pos.y, (int)b.radius);
        } else {
            SDL_SetRenderDrawColor(ren, 90, 190, 255, 255);
            fillCircle(ren, (int)b.pos.x, (int)b.pos.y, (int)b.radius);
        }
    }

    SDL_SetRenderDrawColor(ren, 240, 240, 240, 255);
    int y = 14;
    drawText(ren, 14, y, 3, std::string("MODE: ") + modeName(w.mode));
    y += 24;
    drawText(ren, 14, y, 3, "SCENE: " + std::string(w.scene == Scene::Tunnel ? "TUNNEL TEST" : "MULTIRATE"));
    y += 24;
    drawText(ren, 14, y, 3, "MS/FRAME: " + fmt(msAvg, 3));
    y += 24;
    drawText(ren, 14, y, 3, "BULLET: " + fmt(w.bulletSpeed, 0) + " PX/S");
    y += 24;
    drawText(ren, 14, y, 3, "BODIES: " + std::to_string((int)w.bodies.size()));
    y += 24;
    drawText(ren, 14, y, 3, "SUBSTEPS: " + std::to_string(w.stats.subSteps));
    y += 24;
    drawText(ren, 14, y, 3, "CCD ITERS: " + std::to_string(w.stats.ccdIters));
    y += 24;
    drawText(ren, 14, y, 3, "FRAME: " + std::to_string(frame));
    y += 24;

    if (w.stats.tunneled > 0) {
        SDL_SetRenderDrawColor(ren, 255, 70, 70, 255);
        drawText(ren, 14, y, 4, "TUNNELED: " + std::to_string(w.stats.tunneled));
    } else {
        SDL_SetRenderDrawColor(ren, 90, 230, 120, 255);
        drawText(ren, 14, y, 4, "TUNNELED: 0");
    }

    SDL_SetRenderDrawColor(ren, 150, 150, 160, 255);
    drawText(ren, 14, w.height - 26, 2, "1,2 SCENE   D,C,M MODE   R RESET   SPACE PAUSE   UP,DOWN SPEED   ESC QUIT");

    SDL_RenderPresent(ren);
}

static void runBench(int frames)
{
    const char* sceneNames[] = { "tunnel", "multirate" };
    Scene scenes[] = { Scene::Tunnel, Scene::MultiRate };
    Mode modes[] = { Mode::Discrete, Mode::CCD, Mode::MultiRate };
    const char* modeNames[] = { "discrete", "ccd", "multirate" };

    printf("scene,mode,frames,avg_ms_frame,max_ms_frame,substeps_per_frame,"
           "ccd_iters_per_frame,tunneled,avg_speed_end,hash_run1,hash_run2,deterministic\n");

    for (int s = 0; s < 2; ++s) {
        for (int m = 0; m < 3; ++m) {
            uint64_t hashes[2] = { 0, 0 };
            double avg = 0.0, mx = 0.0, subs = 0.0, iters = 0.0, avgSpeed = 0.0;
            int tun = 0;

            for (int run = 0; run < 2; ++run) {
                World w;
                w.build(scenes[s], 12345u);
                w.mode = modes[m];
                double sum = 0.0, mxLocal = 0.0, subSum = 0.0, iterSum = 0.0;

                for (int f = 0; f < frames; ++f) {
                    w.step();
                    sum += w.stats.msFrame;
                    subSum += w.stats.subSteps;
                    iterSum += w.stats.ccdIters;
                    mxLocal = std::max(mxLocal, w.stats.msFrame);
                }
                hashes[run] = w.stateHash();
                if (run == 0) {
                    avg = sum / frames;
                    mx = mxLocal;
                    subs = subSum / frames;
                    iters = iterSum / frames;
                    tun = w.tunneledCount();
                    avgSpeed = w.averageSpeed();
                }
            }

            printf("%s,%s,%d,%.4f,%.4f,%.2f,%.2f,%d,%.3f,%llu,%llu,%s\n",
                   sceneNames[s], modeNames[m], frames, avg, mx, subs, iters, tun, avgSpeed,
                   (unsigned long long)hashes[0], (unsigned long long)hashes[1],
                   hashes[0] == hashes[1] ? "yes" : "no");
        }
    }
}

static void runSweep()
{
    const float speeds[] = { 1000, 2000, 4000, 6000, 8000, 12000 };
    Mode modes[] = { Mode::Discrete, Mode::MultiRate, Mode::CCD };

    printf("speed_px_s,step_60hz_px,step_240hz_px,discrete,multirate,ccd\n");
    for (float sp : speeds) {
        int res[3];
        for (int m = 0; m < 3; ++m) {
            World w;
            w.bulletSpeed = sp;
            w.build(Scene::Tunnel, 12345u);
            w.mode = modes[m];
            const int need = (int)((w.wallX - 120.0f) / sp * 60.0f) + 3;
            for (int f = 0; f < need; ++f) w.step();
            res[m] = w.tunneledCount();
        }
        printf("%.0f,%.1f,%.1f,%s,%s,%s\n", sp, sp / 60.0f, sp / 240.0f,
               res[0] ? "tunneled" : "hit",
               res[1] ? "tunneled" : "hit",
               res[2] ? "tunneled" : "hit");
    }
}

int main(int argc, char** argv)
{
    bool headless = false, bench = false, sweep = false;
    int every = 1;
    int frames = 0;
    std::string outDir = "frames";
    Scene scene = Scene::Tunnel;
    Mode mode = Mode::Discrete;
    float speed = 2000.0f;

    for (int i = 1; i < argc; ++i) {
        std::string a = argv[i];
        if (a == "--headless") headless = true;
        else if (a == "--bench") bench = true;
        else if (a == "--sweep") sweep = true;
        else if (a == "--every" && i + 1 < argc) every = atoi(argv[++i]);
        else if (a == "--frames" && i + 1 < argc) frames = atoi(argv[++i]);
        else if (a == "--out" && i + 1 < argc) outDir = argv[++i];
        else if (a == "--speed" && i + 1 < argc) speed = (float)atof(argv[++i]);
        else if (a == "--scene" && i + 1 < argc) {
            std::string v = argv[++i];
            scene = (v == "multi" || v == "multirate") ? Scene::MultiRate : Scene::Tunnel;
        }
        else if (a == "--mode" && i + 1 < argc) {
            std::string v = argv[++i];
            if (v == "ccd") mode = Mode::CCD;
            else if (v == "multirate") mode = Mode::MultiRate;
            else mode = Mode::Discrete;
        }
    }

    if (sweep) { runSweep(); return 0; }
    if (bench) { runBench(frames > 0 ? frames : 600); return 0; }

    World w;
    w.bulletSpeed = speed;
    w.build(scene, 12345u);
    w.mode = mode;

    if (SDL_Init(SDL_INIT_VIDEO) != 0) {
        printf("SDL_Init error: %s\n", SDL_GetError());
        return 1;
    }

    SDL_Window* win = nullptr;
    SDL_Renderer* ren = nullptr;
    SDL_Surface* surf = nullptr;

    if (headless) {
        surf = SDL_CreateRGBSurfaceWithFormat(0, w.width, w.height, 32, SDL_PIXELFORMAT_RGBA32);
        ren = SDL_CreateSoftwareRenderer(surf);
    } else {
        win = SDL_CreateWindow("2D rigid body: CCD vs multi-rate",
                               SDL_WINDOWPOS_CENTERED, SDL_WINDOWPOS_CENTERED,
                               w.width, w.height, SDL_WINDOW_SHOWN);
        ren = SDL_CreateRenderer(win, -1, SDL_RENDERER_ACCELERATED | SDL_RENDERER_PRESENTVSYNC);
    }

    if (!ren) {
        printf("renderer error: %s\n", SDL_GetError());
        return 1;
    }

    bool running = true;
    bool paused = false;
    int frame = 0;
    double msAccum = 0.0, msAvg = 0.0;

    while (running) {
        if (!headless) {
            SDL_Event e;
            while (SDL_PollEvent(&e)) {
                if (e.type == SDL_QUIT) running = false;
                if (e.type == SDL_KEYDOWN) {
                    switch (e.key.keysym.sym) {
                        case SDLK_ESCAPE: running = false; break;
                        case SDLK_SPACE: paused = !paused; break;
                        case SDLK_1: w.build(Scene::Tunnel, 12345u); frame = 0; break;
                        case SDLK_2: w.build(Scene::MultiRate, 12345u); frame = 0; break;
                        case SDLK_d: w.mode = Mode::Discrete; w.build(w.scene, 12345u); frame = 0; break;
                        case SDLK_c: w.mode = Mode::CCD; w.build(w.scene, 12345u); frame = 0; break;
                        case SDLK_m: w.mode = Mode::MultiRate; w.build(w.scene, 12345u); frame = 0; break;
                        case SDLK_r: w.build(w.scene, 12345u); frame = 0; break;
                        case SDLK_UP:
                            w.bulletSpeed += 250.0f;
                            w.build(w.scene, 12345u);
                            frame = 0;
                            break;
                        case SDLK_DOWN:
                            w.bulletSpeed = std::max(250.0f, w.bulletSpeed - 250.0f);
                            w.build(w.scene, 12345u);
                            frame = 0;
                            break;
                        default: break;
                    }
                }
            }
        }

        if (!paused) {
            w.step();
            msAccum += w.stats.msFrame;
            frame++;
            if (frame % 15 == 0) {
                msAvg = msAccum / 15.0;
                msAccum = 0.0;
            }
        }

        render(ren, w, msAvg, frame);

        if (headless) {
            if (frame % every == 0) {
                char path[512];
                snprintf(path, sizeof(path), "%s/frame_%05d.bmp", outDir.c_str(), frame);
                SDL_SaveBMP(surf, path);
            }
            if (frames > 0 && frame >= frames) running = false;
        }
    }

    if (surf) SDL_FreeSurface(surf);
    if (ren) SDL_DestroyRenderer(ren);
    if (win) SDL_DestroyWindow(win);
    SDL_Quit();
    return 0;
}
