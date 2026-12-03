// The navigation grid's steep quantization: steepness decided per sheet of each Q x Q block by majority.
#pragma once
#include "NavGridData.h"
#include <unordered_map>
#include <vector>

namespace NavGrid
{
// round 3: the steep quantization. In every Q x Q block of the tile's own cells, the levels linked to each other inside
// the block form sheets; the ground and steep levels of a sheet all take the class most of them have (ties stay steep),
// the model variants staying model variants. Blocks are aligned to the tile, so tiles agree at their edges (each cell
// belongs to one block of one tile).
//
// Passages: a sheet that turns steep keeps its ground levels as ground when they join walkable levels
// that are not steep and that the sheet would otherwise leave apart (a path up a slope, a ledge, a gap between rocks),
// judged in a window of the block and Q cells round it. The sheets are decided one after another in the order of
// their first cell, each with the classes as decided so far (the steep sheets that turned ground first), so that two
// blocks never both drop the way each of them counted on in the other. A join outside the window is not seen, so the
// rule keeps more ground than needed; the cells of the neighbouring tiles count with their classes before the
// quantization. kept counts the ground levels kept.
inline void quantSteep(Dump& d, int Q, long& ns, long& ng, long& kept)
{
    const int w = d.w, b = d.border;
    const size_t nl = d.levels.size();
    std::vector<uint32_t> par(nl);
    for (size_t i = 0; i < nl; ++i)
        par[i] = (uint32_t)i;
    auto find = [&](uint32_t x) {
        while (par[x] != x)
            x = par[x] = par[par[x]];
        return x;
    };
    static const int dx[4] = { -1, 0, 1, 0 }, dz[4] = { 0, 1, 0, -1 };
    const int own = w - 2 * b;
    for (int j = 0; j < own; ++j)
        for (int i = 0; i < own; ++i)
        {
            const int c = (i + b) + (j + b) * w;
            for (uint32_t k = d.start[c]; k < d.start[c + 1]; ++k)
                for (int dir = 1; dir <= 2; ++dir)
                {
                    const uint8_t nk = d.levels[k].con[dir];
                    const int ni = i + dx[dir], nj = j + dz[dir];
                    if (nk == 0xff || ni >= own || nj >= own || ni / Q != i / Q || nj / Q != j / Q)
                        continue;
                    const int nc = (ni + b) + (nj + b) * w;
                    const uint32_t q = d.start[nc] + nk;
                    if (q >= d.start[nc + 1])
                        continue;
                    const uint32_t ra = find((uint32_t)k), rb = find(q);
                    if (ra != rb)
                        par[ra] = rb;
                }
        }
    std::vector<int32_t> vote(nl, 0);
    auto steepA = [](uint8_t a) { return a == A_STEEP || a == A_STEEP_MODEL; };
    auto groundA = [](uint8_t a) { return a == A_GROUND || a == A_GROUND_MODEL; };
    // walkable without steep slopes, before the quantization
    auto openA = [&](uint8_t a) { return a != A_NONE && !steepA(a); };
    std::vector<uint8_t> openNow;
    for (int j = 0; j < own; ++j)
        for (int i = 0; i < own; ++i)
        {
            const int c = (i + b) + (j + b) * w;
            for (uint32_t k = d.start[c]; k < d.start[c + 1]; ++k)
            {
                const uint8_t a = d.levels[k].area();
                vote[find((uint32_t)k)] += steepA(a) ? 1 : groundA(a) ? -1 : 0;
            }
        }
    // the sheets that turn steep and whose ground levels form a passage keep them
    std::vector<uint8_t> keep;
    {
        keep.assign(nl, 0);
        // walkable without steep slopes as decided so far: the classes before, with the steep levels of the sheets
        // that turn ground opened
        openNow.assign(nl, 0);
        for (uint32_t k = 0; k < nl; ++k)
            openNow[k] = openA(d.levels[k].area());
        // the ground levels of each sheet that turns steep, in the order of their first level
        std::unordered_map<uint32_t, size_t> sheetIdx;
        std::vector<std::vector<uint32_t>> groundOf;
        std::vector<int> cellOf(nl, -1);
        for (int j = 0; j < own; ++j)
            for (int i = 0; i < own; ++i)
            {
                const int c = (i + b) + (j + b) * w;
                for (uint32_t k = d.start[c]; k < d.start[c + 1]; ++k)
                {
                    cellOf[k] = c;
                    const uint32_t r = find(k);
                    if (vote[r] < 0 && steepA(d.levels[k].area()))
                        openNow[k] = 1;
                    if (vote[r] >= 0 && groundA(d.levels[k].area()))
                    {
                        auto it = sheetIdx.find(r);
                        if (it == sheetIdx.end())
                        {
                            it = sheetIdx.emplace(r, groundOf.size()).first;
                            groundOf.emplace_back();
                        }
                        groundOf[it->second].push_back(k);
                    }
                }
            }
        std::vector<uint8_t> inSheet(nl, 0);
        std::unordered_map<uint32_t, uint32_t> wpar;
        auto wfind = [&](uint32_t x) {
            uint32_t r = x;
            while (wpar[r] != r)
                r = wpar[r];
            while (wpar[x] != r)
            {
                const uint32_t n = wpar[x];
                wpar[x] = r;
                x = n;
            }
            return r;
        };
        for (std::vector<uint32_t>& g : groundOf)
        {
            const int c0 = cellOf[g[0]];
            const int bi = ((c0 % w) - b) / Q, bj = ((c0 / w) - b) / Q;
            const int x0 = std::max(-b, bi * Q - Q), x1 = std::min(own + b - 1, bi * Q + 2 * Q - 1);
            const int z0 = std::max(-b, bj * Q - Q), z1 = std::min(own + b - 1, bj * Q + 2 * Q - 1);
            for (uint32_t k : g)
                inSheet[k] = 1;
            // the open levels of the window without the sheet's ground, joined by their links inside the window
            wpar.clear();
            for (int z = z0; z <= z1; ++z)
                for (int x = x0; x <= x1; ++x)
                {
                    const int c = (x + b) + (z + b) * w;
                    for (uint32_t k = d.start[c]; k < d.start[c + 1]; ++k)
                        if (!inSheet[k] && openNow[k])
                            wpar[k] = k;
                }
            for (int z = z0; z <= z1; ++z)
                for (int x = x0; x <= x1; ++x)
                {
                    const int c = (x + b) + (z + b) * w;
                    for (uint32_t k = d.start[c]; k < d.start[c + 1]; ++k)
                    {
                        if (!wpar.count(k))
                            continue;
                        for (int dir = 1; dir <= 2; ++dir)
                        {
                            const uint8_t nk = d.levels[k].con[dir];
                            const int nx = x + dx[dir], nz = z + dz[dir];
                            if (nk == 0xff || nx > x1 || nz > z1)
                                continue;
                            const int nc = (nx + b) + (nz + b) * w;
                            const uint32_t q = d.start[nc] + nk;
                            if (q >= d.start[nc + 1] || !wpar.count(q))
                                continue;
                            const uint32_t ra = wfind(k), rb = wfind(q);
                            if (ra != rb)
                                wpar[ra] = rb;
                        }
                    }
                }
            // the sheet's ground touches two open regions the window keeps apart without it: a passage
            uint32_t first = 0xffffffffu;
            bool passage = false;
            for (uint32_t k : g)
            {
                const int c = cellOf[k];
                const int x = (c % w) - b, z = (c / w) - b;
                for (int dir = 0; dir < 4 && !passage; ++dir)
                {
                    const uint8_t nk = d.levels[k].con[dir];
                    const int nx = x + dx[dir], nz = z + dz[dir];
                    if (nk == 0xff || nx < -b || nz < -b || nx >= own + b || nz >= own + b)
                        continue;
                    const int nc = (nx + b) + (nz + b) * w;
                    const uint32_t q = d.start[nc] + nk;
                    if (q >= d.start[nc + 1] || !wpar.count(q))
                        continue;
                    const uint32_t r = wfind(q);
                    if (first == 0xffffffffu)
                        first = r;
                    else if (r != first)
                        passage = true;
                }
                if (passage)
                    break;
            }
            for (uint32_t k : g)
            {
                inSheet[k] = 0;
                if (passage)
                    keep[k] = 1;
                else
                    openNow[k] = 0;  // turns steep: the later sheets see it closed
            }
            if (passage)
                kept += (long)g.size();
        }
    }
    for (int j = 0; j < own; ++j)
        for (int i = 0; i < own; ++i)
        {
            const int c = (i + b) + (j + b) * w;
            for (uint32_t k = d.start[c]; k < d.start[c + 1]; ++k)
            {
                DLevel& L = d.levels[k];
                const uint8_t a = L.area();
                if (keep[k])
                    continue;
                const bool st = vote[find((uint32_t)k)] >= 0;
                uint8_t na = a;
                if (st && a == A_GROUND) na = A_STEEP;
                else if (st && a == A_GROUND_MODEL) na = A_STEEP_MODEL;
                else if (!st && a == A_STEEP) na = A_GROUND;
                else if (!st && a == A_STEEP_MODEL) na = A_GROUND_MODEL;
                if (na != a)
                {
                    L.info = (uint8_t)((L.info & ~15) | na);
                    (steepA(a) ? ns : ng)++;
                }
            }
        }
}
}
