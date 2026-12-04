// The navigation grid (option B, the client-rule grid as the server's path data): the level classes and their
// navigation flags, the generator's grid stage (one tile's grid with its border ring, as TileBuilder writes it for the
// encoder), and the server's terrain heights read from the .map files exactly as GridMap computes them (the encoder
// derives most level heights from them, and the reader of a tile uses the same function).
#pragma once
#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <string>
#include <vector>
#include <zlib.h>

namespace NavGrid
{
// Area values of the dump's info byte (GridMapDefines.h NavMeshAreas).
enum Area : uint8_t
{
    A_NONE = 0, A_GROUND = 1, A_GROUND_MODEL = 2, A_STEEP = 3, A_STEEP_MODEL = 4, A_WATER_TRANSITION = 5,
    A_WATER = 6, A_MAGMA = 7, A_SLIME = 8,
};

// NavTerrain flags (MoveMapSharedDefines.h), as TileBuilder.cpp maps the areas to polygon flags.
enum NavFlag : uint16_t
{
    NAV_GROUND = 0x01, NAV_MAGMA = 0x02, NAV_SLIME = 0x04, NAV_WATER = 0x08, NAV_STEEP_SLOPES = 0x10,
};

inline uint16_t navFlags(uint8_t area)
{
    switch (area)
    {
    case A_GROUND: case A_GROUND_MODEL: return NAV_GROUND;
    case A_STEEP: case A_STEEP_MODEL: return NAV_GROUND | NAV_STEEP_SLOPES;
    case A_WATER_TRANSITION: return NAV_GROUND | NAV_WATER;
    case A_WATER: return NAV_WATER;
    case A_MAGMA: return NAV_MAGMA;
    case A_SLIME: return NAV_SLIME;
    default: return 0;
    }
}

struct DLevel
{
    float t;
    uint8_t info;   // bits 0-3 area, bit 4 terrain, bits 5-6 class
    uint8_t con[4];
    uint8_t area() const { return info & 15; }
    bool terrain() const { return info & 16; }
    uint8_t cls() const { return (info >> 5) & 3; }
};

struct DExit
{
    int32_t cellA, cellB;
    float sA, sB;
};

// a swim link of the stage: level k of cell (dump index) to level kb of the cell gap cells away in direction dir
// (Recast's; gap 1 is the neighbour cell)
struct DSwim
{
    int32_t cell;
    uint8_t k, dir, kb, gap;
};

// One tile's grid as the generator wrote it: w x w cells with the border ring; cell (i, j) is index i + j * w,
// Recast x (world Y) = ox + i * cs, Recast z (world X) = oz + j * cs at its lower corner.
struct Dump
{
    int w = 0, border = 0, map = 0, tx = 0, ty = 0;
    float ox = 0, oz = 0, cs = 0;
    std::vector<uint32_t> start;  // w*w + 1
    std::vector<DLevel> levels;
    std::vector<DExit> exits;
    // the swim links (both directions of each pair), sorted by cell, level and direction; swimStart[level index] is the
    // first of the level's (size levels + 1)
    std::vector<DSwim> swims;
    std::vector<uint32_t> swimStart;

    bool read(const std::string& path)
    {
        gzFile f = gzopen(path.c_str(), "rb");
        if (!f)
            return false;
        gzbuffer(f, 1 << 20);
        char magic[4];
        int32_t hdr[2];
        float org[3];
        int32_t id[4];
        bool ok = gzread(f, magic, 4) == 4 && !memcmp(magic, "NGS1", 4) && gzread(f, hdr, sizeof(hdr)) == sizeof(hdr) &&
                  gzread(f, org, sizeof(org)) == sizeof(org) && gzread(f, id, sizeof(id)) == sizeof(id);
        if (!ok)
        {
            gzclose(f);
            return false;
        }
        w = hdr[0]; border = hdr[1]; ox = org[0]; oz = org[1]; cs = org[2];
        map = id[0]; tx = id[1]; ty = id[2];
        const uint32_t nl = (uint32_t)id[3];
        std::vector<uint8_t> cnt((size_t)w * w);
        ok = gzread(f, cnt.data(), (unsigned)cnt.size()) == (int)cnt.size();
        start.resize(cnt.size() + 1);
        start[0] = 0;
        for (size_t c = 0; c < cnt.size(); ++c)
            start[c + 1] = start[c] + cnt[c];
        ok = ok && start.back() == nl;
        levels.resize(nl);
        std::vector<uint8_t> rec((size_t)nl * 9);
        size_t got = 0;
        while (ok && got < rec.size())
        {
            const unsigned want = (unsigned)std::min<size_t>(rec.size() - got, 1u << 30);
            const int r = gzread(f, rec.data() + got, want);
            if (r <= 0)
                ok = false;
            else
                got += (size_t)r;
        }
        for (uint32_t k = 0; ok && k < nl; ++k)
        {
            memcpy(&levels[k].t, &rec[(size_t)k * 9], 4);
            levels[k].info = rec[(size_t)k * 9 + 4];
            memcpy(levels[k].con, &rec[(size_t)k * 9 + 5], 4);
        }
        int32_t ne = 0;
        if (ok && gzread(f, &ne, 4) == 4)
        {
            exits.resize(ne);
            for (int k = 0; k < ne; ++k)
            {
                int32_t cc[2];
                float ss[2];
                gzread(f, cc, sizeof(cc));
                gzread(f, ss, sizeof(ss));
                exits[k] = { cc[0], cc[1], ss[0], ss[1] };
            }
            // the swim links (a stage written before them has none)
            int32_t ns = 0;
            if (gzread(f, &ns, 4) == 4 && ns > 0)
            {
                swims.resize(ns);
                if (gzread(f, swims.data(), (unsigned)(sizeof(DSwim) * ns)) != (int)(sizeof(DSwim) * ns))
                    ok = false;
            }
        }
        gzclose(f);
        for (const DSwim& x : swims)
            if (x.cell < 0 || x.cell >= w * w || x.k >= count(x.cell) || x.dir > 3 || x.gap < 1)
                ok = false;
        if (!ok)
            return false;
        std::sort(swims.begin(), swims.end(), [](const DSwim& a, const DSwim& b) {
            return a.cell != b.cell ? a.cell < b.cell : a.k != b.k ? a.k < b.k : a.dir != b.dir ? a.dir < b.dir : a.kb < b.kb;
        });
        swimStart.assign(levels.size() + 1, 0);
        for (const DSwim& x : swims)
            swimStart[start[x.cell] + x.k + 1]++;
        for (size_t q = 0; q < levels.size(); ++q)
            swimStart[q + 1] += swimStart[q];
        return ok;
    }
    uint32_t count(int c) const { return start[c + 1] - start[c]; }
    bool own(int i, int j) const { return i >= border && j >= border && i < w - border && j < w - border; }
};

// Recast direction offsets (rcGetDirOffsetX/Y): 0 = -x, 1 = +z, 2 = +x, 3 = -z.
inline int dirX(int d) { static const int o[4] = { -1, 0, 1, 0 }; return o[d]; }
inline int dirZ(int d) { static const int o[4] = { 0, 1, 0, -1 }; return o[d]; }

// The server's terrain height (GridMap::getHeightFromFloat/Uint16/Uint8 and getHeightFromFlat), per .map file.
struct MapHeights
{
    bool loaded = false, flat = true;
    float gridHeight = 0, mult = 0;
    std::vector<float> v9, v8;  // decoded to floats exactly as the server's formulas do (h * mult + gridHeight)
    int kind = 0;               // 0 float, 1 uint16, 2 uint8
    std::vector<uint16_t> u9, u8;
    std::vector<uint8_t> b9, b8;

    bool load(const std::string& path)
    {
        FILE* f = fopen(path.c_str(), "rb");
        if (!f)
            return false;
        uint32_t h[10];
        if (fread(h, 4, 10, f) != 10)
        {
            fclose(f);
            return false;
        }
        fseek(f, h[4], SEEK_SET);
        uint32_t fourcc, flags;
        float gh, gmax;
        fread(&fourcc, 4, 1, f);
        fread(&flags, 4, 1, f);
        fread(&gh, 4, 1, f);
        fread(&gmax, 4, 1, f);
        gridHeight = gh;
        loaded = true;
        if (flags & 1)
        {
            flat = true;
            fclose(f);
            return true;
        }
        flat = false;
        if (flags & 2)
        {
            kind = 1;
            u9.resize(129 * 129);
            u8.resize(128 * 128);
            fread(u9.data(), 2, u9.size(), f);
            fread(u8.data(), 2, u8.size(), f);
            mult = (gmax - gh) / 65535;
        }
        else if (flags & 4)
        {
            kind = 2;
            b9.resize(129 * 129);
            b8.resize(128 * 128);
            fread(b9.data(), 1, b9.size(), f);
            fread(b8.data(), 1, b8.size(), f);
            mult = (gmax - gh) / 255;
        }
        else
        {
            kind = 0;
            v9.resize(129 * 129);
            v8.resize(128 * 128);
            fread(v9.data(), 4, v9.size(), f);
            fread(v8.data(), 4, v8.size(), f);
        }
        fclose(f);
        return true;
    }

    // world x, y
    float height(float x, float y) const
    {
        if (flat)
            return gridHeight;
        x = 128 * (32 - x / 533.33333f);
        y = 128 * (32 - y / 533.33333f);
        int xi = (int)x, yi = (int)y;
        x -= xi;
        y -= yi;
        xi &= 127;
        yi &= 127;
        auto V9 = [&](int a, int b) -> float
        {
            const int k = a * 129 + b;
            return kind == 0 ? v9[k] : kind == 1 ? (float)u9[k] : (float)b9[k];
        };
        auto V8 = [&](int a, int b) -> float
        {
            const int k = a * 128 + b;
            return kind == 0 ? v8[k] : kind == 1 ? (float)u8[k] : (float)b8[k];
        };
        // GridMap::getHeightFromFloat; the integer variants use the same formula on the raw values, then
        // scale (a * x + b * y + c) * mult + gridHeight, as getHeightFromUint16 does.
        float a, b, c;
        if (x + y < 1)
        {
            if (x > y)
            {
                const float h1 = V9(xi, yi), h2 = V9(xi + 1, yi), h5 = 2 * V8(xi, yi);
                a = h2 - h1; b = h5 - h1 - h2; c = h1;
            }
            else
            {
                const float h1 = V9(xi, yi), h3 = V9(xi, yi + 1), h5 = 2 * V8(xi, yi);
                a = h5 - h1 - h3; b = h3 - h1; c = h1;
            }
        }
        else
        {
            if (x > y)
            {
                const float h2 = V9(xi + 1, yi), h4 = V9(xi + 1, yi + 1), h5 = 2 * V8(xi, yi);
                a = h2 + h4 - h5; b = h4 - h2; c = h5 - h4;
            }
            else
            {
                const float h3 = V9(xi, yi + 1), h4 = V9(xi + 1, yi + 1), h5 = 2 * V8(xi, yi);
                a = h4 - h3; b = h3 + h4 - h5; c = h5 - h4;
            }
        }
        const float r = a * x + b * y + c;
        return kind == 0 ? r : r * mult + gridHeight;
    }
};

// The .map files of one map, by grid (gx from world X, gy from world Y), loaded on demand.
struct MapTerrain
{
    std::string dir;
    int map = 0;
    MapHeights g[64][64];
    bool tried[64][64] = {};

    // world x, y; false where the server has no .map file
    bool height(float x, float y, float& h)
    {
        const int gx = (int)(32 - x / 533.33333f), gy = (int)(32 - y / 533.33333f);
        if (gx < 0 || gy < 0 || gx > 63 || gy > 63)
            return false;
        if (!tried[gx][gy])
        {
            tried[gx][gy] = true;
            char name[64];
            snprintf(name, sizeof(name), "/%03d%02d%02d.map", map, gx, gy);
            g[gx][gy].load(dir + name);
        }
        if (!g[gx][gy].loaded)
            return false;
        h = g[gx][gy].height(x, y);
        return true;
    }
};
}
