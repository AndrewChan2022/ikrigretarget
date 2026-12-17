#include <glm/glm.hpp>
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <fstream>
#include <fcntl.h>
#include <io.h>
#include <vector>
#include <string>
using namespace glm;
using namespace std;

constexpr int W = 640;
constexpr int H = 550;
constexpr int AA = 2;
constexpr int N = 61;
const vec3 rightAxis(-.93633f, -.35112f, 0);
const vec3 view = normalize(vec3(-.35112f, .93633f, .225f));
const vec3 vert = normalize(cross(view, rightAxis));
const vec3 light = normalize(vec3(.6f, .45f, .85f));
const vec3 halfway = normalize(light + view);
const vec3 rim = normalize(vec3(-1, -1, 1));
const vec3 sheen = normalize(rim + view);
const vec3 palette[] = {{37, 93, 230}, {239, 93, 23},   {43, 54, 77}, {228, 236, 245},
                        {15, 29, 51},  {137, 249, 255}, {67, 80, 100}};
struct Body
{
    vec3 p;
    vec3 x;
    vec3 y;
    vec3 z;
    vec3 size;
    float mat;
};
static_assert(sizeof(Body) == 16 * sizeof(float));
struct Pixel
{
    float depth;
    vec3 normal;
    int id;
};
struct RGB
{
    unsigned char r;
    unsigned char g;
    unsigned char b;
};
static_assert(sizeof(RGB) == 3);
struct Stage
{
    float scale;
    float x0;
    float y0;
    float ground;
    vector<vec3> floor;
    vector<vec3> world;

    Stage(bool flair)
    {
        scale = (flair ? 271.f : 238.f) * AA;
        x0 = W * AA * .5f + (flair ? -.036f : .465f) * scale;
        y0 = H * AA * (flair ? .81f : .871f);
        ground = flair ? -.08f : -.012f;
        for (int y = 0; y < H * AA; ++y)
        {
            for (int x = 0; x < W * AA; ++x)
            {
                vec3 p = ray(x, y);
                p += view * ((ground - p.z) / view.z);
                float d = y / float(H * AA);
                float grid = glm::min(abs(remainder(p.x, .4f)), abs(remainder(p.y, .4f)) * .4f);
                float amount = (1 - smoothstep(.0005f, .0045f, grid)) * smoothstep(.4f, .91f, d);
                floor.push_back(vec3(236, 240, 246) + vec3(7, 6, 5) * (1.f - d) - vec3(27, 23, 17) * amount);
                world.push_back(p);
            }
        }
    }

    vec3 ray(int x, int y) const
    {
        return rightAxis * ((x + .5f - x0) / scale) + vert * ((y0 - y - .5f) / scale);
    }

    void draw(const Body *body, int side, RGB *image) const
    {
        vector<Pixel> pixels(W * H * AA * AA, Pixel{-100, {}, -1});
        vector<float> shadow(pixels.size());
        const int w = W * AA;
        const int h = H * AA;
        for (int i = 0; i < N; ++i)
        {
            const Body &b = body[i];
            const mat3 frame(b.x / b.size.x, b.y / b.size.y, b.z / b.size.z);
            const mat3 inv = transpose(frame);
            const vec3 d = inv * view;
            const float aa = dot(d, d);
            float radius = glm::max(b.size.x, glm::max(b.size.y, b.size.z)) * scale + 1;
            float sx = x0 + dot(b.p, rightAxis) * scale;
            float sy = y0 - dot(b.p, vert) * scale;
            int ymax = std::min(h, int(sy + radius + 1));
            int xmax = std::min(w, int(sx + radius + 1));
            for (int y = std::max(0, int(sy - radius)); y < ymax; ++y)
            {
                for (int x = std::max(0, int(sx - radius)); x < xmax; ++x)
                {
                    vec3 offset = inv * (ray(x, y) - b.p);
                    float bb = dot(offset, d);
                    float disc = bb * bb - aa * (dot(offset, offset) - 1);
                    if (disc <= 0)
                    {
                        continue;
                    }
                    float t = (sqrtf(disc) - bb) / aa;
                    auto &px = pixels[y * w + x];
                    if (t > px.depth)
                    {
                        px = {t, normalize(frame * (offset + d * t)), i};
                    }
                }
            }
            float elev = glm::max(0.f, b.p.z - ground);
            float spread = .098f + .36f * elev;
            vec3 foot = b.p - vec3(.17f, .17f, 1.f) * elev;
            float fx = x0 + dot(foot, rightAxis) * scale;
            float fy = y0 - dot(foot, vert) * scale;
            float invspread = 1.f / (spread * spread);
            float weight = glm::min(.29f, .0017f * invspread);
            for (int y = std::max(0, int(fy - spread * scale * .52f));
                 y < std::min(h, int(fy + spread * scale * .52f)); ++y)
            {
                for (int x = std::max(0, int(fx - spread * scale * 2.3f));
                     x < std::min(w, int(fx + spread * scale * 2.3f)); ++x)
                {
                    vec3 diff = world[y * w + x] - foot;
                    float f = glm::max(0.f, 1.f - .2f * dot(diff, diff) * invspread);
                    shadow[y * w + x] += weight * f * f * f * f;
                }
            }
        }
        for (int y = 0; y < H; ++y)
        {
            for (int x = 0; x < W; ++x)
            {
                vec3 sum(0);
                for (int k = 0; k < AA * AA; ++k)
                {
                    int col = x * AA + k % AA;
                    int row = y * AA + k / AA;
                    int p = row * w + col;
                    auto px = pixels[p];
                    if (px.id < 0)
                    {
                        sum += floor[p] - vec3(121, 111, 91) * glm::min(.86f, shadow[p]);
                        continue;
                    }
                    vec3 n = px.normal;
                    int mat = int(body[px.id].mat);
                    float diffuse = glm::max(0.f, dot(n, light));
                    float edge = glm::max(0.f, dot(n, rim));
                    float spec = powf(glm::max(0.f, dot(n, halfway)), mat == 4 ? 43.f : 28.f);
                    float spec2 = powf(glm::max(0.f, dot(n, sheen)), 21.f);
                    float fresnel = powf(1 - glm::max(0.f, dot(n, view)), 3.f);
                    float occ = 0;
                    for (int dy = -1; dy <= 1; ++dy)
                    {
                        for (int dx = -1; dx <= 1; ++dx)
                        {
                            int index = p + AA * 7 * (dy * w + dx);
                            if (index >= 0 && index < w * h && pixels[index].id != px.id)
                            {
                                float f = pixels[index].depth - px.depth;
                                occ += smoothstep(.0f, .06f, f) * (1 - smoothstep(.12f, .32f, f));
                            }
                        }
                    }
                    vec3 c = palette[mat] * (.62f + .44f * diffuse + .15f * n.z + .24f * edge);
                    c += vec3(1, .98f, .93f) * spec * (mat == 4 ? 104.f : 49.f);
                    c += vec3(.8f, .86f, 1.f) * (38.f * fresnel + 70.f * spec2);
                    c += vec3(4, 7, 11) * (1 - diffuse);
                    c *= 1 - .048f * occ;
                    if (mat == 5)
                    {
                        c = palette[5];
                    }
                    sum += clamp(c, vec3(0), vec3(255));
                }
                auto out = u8vec3(sum / float(AA * AA) + .5f);
                image[y * W * 2 + x + side * W] = {out.x, out.y, out.z};
            }
        }
    }
};

int main(int argc, char **argv)
{
    if (argc != 2 || (string(argv[1]) != "flair" && string(argv[1]) != "hip"))
    {
        fprintf(stderr, "Usage: stage <hip|flair>\n");
        return 1;
    }
    const string name = argv[1];
    ifstream input(name + ".bin", ios::binary | ios::ate);
    const streamoff bytes = input.tellg();
    constexpr streamoff pairBytes = 2 * N * sizeof(Body);
    if (bytes <= 0 || bytes % pairBytes != 0)
    {
        fprintf(stderr, "Invalid scene data\n");
        return 1;
    }
    const int frames = static_cast<int>(bytes / pairBytes);
    vector<Body> data(frames * N * 2);
    input.seekg(0);
    if (!input.read(reinterpret_cast<char *>(data.data()), bytes))
    {
        return 1;
    }
    if (_setmode(_fileno(stdout), _O_BINARY) == -1)
    {
        return 1;
    }

    const Stage stage(name == "flair");
    int failed = 0;
    // Render concurrently but stream RGB frames to FFmpeg in presentation order.
#pragma omp parallel for ordered schedule(dynamic) num_threads(8)
    for (int frame = 0; frame < frames; ++frame)
    {
        vector<RGB> image(W * H * 2);
        stage.draw(&data[frame * N], 0, image.data());
        stage.draw(&data[(frames + frame) * N], 1, image.data());
#pragma omp ordered
        {
            if (fwrite(image.data(), sizeof(RGB), image.size(), stdout) != image.size())
            {
                failed = 1;
            }
        }
    }
    if (fflush(stdout) != 0)
    {
        return 1;
    }
    return failed;
}
