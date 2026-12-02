// The navigation grid's steep quantization: steepness decided per sheet of each Q x Q block by majority.
#pragma once
#include "NavGridData.h"
#include <vector>

namespace NavGrid
{
// round 3: the steep quantization. In every Q x Q block of the tile's own cells, the levels linked to each other inside
// the block form sheets; the ground and steep levels of a sheet all take the class most of them have (ties stay steep),
// the model variants staying model variants. Blocks are aligned to the tile, so tiles agree at their edges (each cell
// belongs to one block of one tile).
inline void quantSteep(Dump& d, int Q, long& ns, long& ng)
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
    for (int j = 0; j < own; ++j)
        for (int i = 0; i < own; ++i)
        {
            const int c = (i + b) + (j + b) * w;
            for (uint32_t k = d.start[c]; k < d.start[c + 1]; ++k)
            {
                DLevel& L = d.levels[k];
                const uint8_t a = L.area();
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
