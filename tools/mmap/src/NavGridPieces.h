// The navigation grid's pieces of one tile: rectangles of one fully linked sheet of levels, up to 256 cells a side.
#pragma once
#include "NavGridData.h"
#include <cstdint>
#include <algorithm>
#include <cmath>
#include <vector>

namespace NavGrid
{
struct TPieceRect
{
    int x0, z0, x1, z1;  // own cell coordinates, inclusive
    uint8_t group;       // filter groups of its levels (bit 1 << groupOf)
};

// own (i, j) of a dump with its border b
struct OwnView
{
    const Dump& d;
    int b;
    explicit OwnView(const Dump& dd) : d(dd), b(dd.border) {}
    int cidx(int i, int j) const { return (i + b) + (j + b) * d.w; }
    uint32_t s(int i, int j) const { return d.start[cidx(i, j)]; }
    uint32_t n(int i, int j) const { return d.count(cidx(i, j)); }
    const DLevel& L(int i, int j, int k) const { return d.levels[d.start[cidx(i, j)] + k]; }
};

inline uint8_t groupOfArea(uint8_t area)
{
    switch (area)
    {
    case 1: case 2: return 0;
    case 3: case 4: return 1;
    case 5: return 2;
    case 6: return 3;
    case 7: return 4;
    case 8: return 5;
    default: return 6;
    }
}

// pieces of the tile; piece is indexed by the dump's level index (border levels stay -1)
// policy: 0 the larger of x first and z first; 1 grown as a square (a column and a row in turn) ; 2 the best of the
// three by area times the square root of the side ratio (compact pieces)
inline int& piecePolicy()
{
    static int p = 2;
    return p;
}
// pieces of one filter group each (ground, steep, water transition, water, magma, slime), so that no filter the server
// uses meets a level it excludes inside a piece it allows
inline void tilePieces(const OwnView& o, int cap, std::vector<int32_t>& piece, std::vector<TPieceRect>& rects)
{
    const int policy = piecePolicy();
    const int N = 2000;
    piece.assign(o.d.levels.size(), -1);
    rects.clear();
    auto lvlIdx = [&](int i, int j, int k) { return (size_t)o.s(i, j) + k; };
    // the class a piece keeps throughout
    auto steep = [&](int i, int j, int k) -> int {
        return (int)groupOfArea(o.L(i, j, k).area());
    };
    std::vector<uint8_t> sa, sb;  // sheets: level per cell of the rectangle, row-major w x h
    auto grow = [&](int i, int j, int k, int st, bool xfirst, int& w, int& h, std::vector<uint8_t>& sh) {
        auto ok = [&](int x, int z, int nk) {
            if (nk == 0xff)
                return false;
            if (piece[lvlIdx(x, z, nk)] >= 0)
                return false;
            if (steep(x, z, nk) != st)
                return false;
            return true;
        };
        sh.clear();
        if (xfirst)
        {
            std::vector<uint8_t> row(1, (uint8_t)k);
            w = 1;
            while (i + w < N && w < cap)
            {
                const uint8_t nk = o.L(i + w - 1, j, row[w - 1]).con[2];
                if (!ok(i + w, j, nk))
                    break;
                row.push_back(nk);
                ++w;
            }
            sh = row;
            h = 1;
            std::vector<uint8_t> nr(w);
            while (j + h < N && h < cap)
            {
                bool good = true;
                for (int x = 0; x < w && good; ++x)
                {
                    const uint8_t nk = o.L(i + x, j + h - 1, sh[(h - 1) * w + x]).con[1];
                    if (!ok(i + x, j + h, nk))
                        good = false;
                    else
                    {
                        nr[x] = nk;
                        if (x > 0 && o.L(i + x - 1, j + h, nr[x - 1]).con[2] != nk)
                            good = false;
                    }
                }
                if (!good)
                    break;
                sh.insert(sh.end(), nr.begin(), nr.end());
                ++h;
            }
        }
        else
        {
            // column first: build the sheet column-major, then transpose to row-major
            std::vector<uint8_t> col(1, (uint8_t)k);
            h = 1;
            while (j + h < N && h < cap)
            {
                const uint8_t nk = o.L(i, j + h - 1, col[h - 1]).con[1];
                if (!ok(i, j + h, nk))
                    break;
                col.push_back(nk);
                ++h;
            }
            std::vector<uint8_t> cm = col;  // column-major
            w = 1;
            std::vector<uint8_t> nc(h);
            while (i + w < N && w < cap)
            {
                bool good = true;
                for (int z = 0; z < h && good; ++z)
                {
                    const uint8_t nk = o.L(i + w - 1, j + z, cm[(w - 1) * h + z]).con[2];
                    if (!ok(i + w, j + z, nk))
                        good = false;
                    else
                    {
                        nc[z] = nk;
                        if (z > 0 && o.L(i + w, j + z - 1, nc[z - 1]).con[1] != nk)
                            good = false;
                    }
                }
                if (!good)
                    break;
                cm.insert(cm.end(), nc.begin(), nc.end());
                ++w;
            }
            sh.resize((size_t)w * h);
            for (int x = 0; x < w; ++x)
                for (int z = 0; z < h; ++z)
                    sh[(size_t)z * w + x] = cm[(size_t)x * h + z];
        }
        return w * h;
    };
    std::vector<uint8_t> sc, sqbuf((size_t)cap * cap);
    // grown as a square: a column to the east and a row to the north in turn, each while it is fully linked
    auto growSquare = [&](int i, int j, int k, int st, int& w, int& h, std::vector<uint8_t>& sh) {
        auto ok = [&](int x, int z, int nk) {
            return nk != 0xff && piece[lvlIdx(x, z, nk)] < 0 && steep(x, z, nk) == st;
        };
        // the sheet in a cap x cap row-major work array, copied out at the end
        std::vector<uint8_t>& wk = sqbuf;
        wk[0] = (uint8_t)k;
        w = 1;
        h = 1;
        bool canX = true, canZ = true;
        std::vector<uint8_t> nl(cap);
        while (canX || canZ)
        {
            if (canX)
            {
                if (i + w >= N || w >= cap)
                    canX = false;
                else
                {
                    bool good = true;
                    for (int z = 0; z < h && good; ++z)
                    {
                        const uint8_t nk = o.L(i + w - 1, j + z, wk[(size_t)z * cap + w - 1]).con[2];
                        if (!ok(i + w, j + z, nk))
                            good = false;
                        else
                        {
                            nl[z] = nk;
                            if (z > 0 && o.L(i + w, j + z - 1, nl[z - 1]).con[1] != nk)
                                good = false;
                        }
                    }
                    if (good)
                    {
                        for (int z = 0; z < h; ++z)
                            wk[(size_t)z * cap + w] = nl[z];
                        ++w;
                    }
                    else
                        canX = false;
                }
            }
            if (canZ)
            {
                if (j + h >= N || h >= cap)
                    canZ = false;
                else
                {
                    bool good = true;
                    for (int x = 0; x < w && good; ++x)
                    {
                        const uint8_t nk = o.L(i + x, j + h - 1, wk[(size_t)(h - 1) * cap + x]).con[1];
                        if (!ok(i + x, j + h, nk))
                            good = false;
                        else
                        {
                            nl[x] = nk;
                            if (x > 0 && o.L(i + x - 1, j + h, nl[x - 1]).con[2] != nk)
                                good = false;
                        }
                    }
                    if (good)
                    {
                        for (int x = 0; x < w; ++x)
                            wk[(size_t)h * cap + x] = nl[x];
                        ++h;
                    }
                    else
                        canZ = false;
                }
            }
        }
        // to a w x h row-major sheet
        sh.resize((size_t)w * h);
        for (int z = 0; z < h; ++z)
            for (int x = 0; x < w; ++x)
                sh[(size_t)z * w + x] = wk[(size_t)z * cap + x];
        return w * h;
    };
    for (int j = 0; j < N; ++j)
        for (int i = 0; i < N; ++i)
        {
            const int n = (int)o.n(i, j);
            for (int k = 0; k < n; ++k)
            {
                if (piece[lvlIdx(i, j, k)] >= 0)
                    continue;
                const int st = steep(i, j, k);
                int wa, ha, wb, hb, wc = 0, hc = 0;
                int w, h;
                const std::vector<uint8_t>* shp;
                if (policy == 1)
                {
                    growSquare(i, j, k, st, wc, hc, sc);
                    w = wc;
                    h = hc;
                    shp = &sc;
                }
                else
                {
                    const int na = grow(i, j, k, st, true, wa, ha, sa);
                    const int nb = grow(i, j, k, st, false, wb, hb, sb);
                    if (policy == 0)
                    {
                        const bool useA = na >= nb;
                        w = useA ? wa : wb;
                        h = useA ? ha : hb;
                        shp = useA ? &sa : &sb;
                    }
                    else
                    {
                        growSquare(i, j, k, st, wc, hc, sc);
                        auto score = [](int ww, int hh) { return ww * hh * sqrt((double)std::min(ww, hh) / std::max(ww, hh)); };
                        const double s0 = score(wa, ha), s1 = score(wb, hb), s2 = score(wc, hc);
                        if (s2 >= s0 && s2 >= s1)
                        {
                            w = wc; h = hc; shp = &sc;
                        }
                        else if (s0 >= s1)
                        {
                            w = wa; h = ha; shp = &sa;
                        }
                        else
                        {
                            w = wb; h = hb; shp = &sb;
                        }
                    }
                }
                const std::vector<uint8_t>& sh = *shp;
                const int32_t q = (int32_t)rects.size();
                uint8_t mask = 0;
                for (int z = 0; z < h; ++z)
                    for (int x = 0; x < w; ++x)
                    {
                        const uint8_t lk = sh[(size_t)z * w + x];
                        piece[lvlIdx(i + x, j + z, lk)] = q;
                        mask |= (uint8_t)(1 << groupOfArea(o.L(i + x, j + z, lk).area()));
                    }
                rects.push_back({ i, j, i + w - 1, j + h - 1, mask });
            }
        }
}
}
