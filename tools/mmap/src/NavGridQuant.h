// The navigation grid's steep quantization: steepness decided per sheet of each Q x Q block by majority, without
// opening or closing ways across steep ground.
#pragma once
#include "NavGridData.h"
#include <unordered_map>
#include <vector>

namespace NavGrid
{
// The steep quantization. In every Q x Q block of the tile's own cells, the levels linked to each other inside the
// block form sheets; the ground and steep levels of a sheet all take the class most of them have (ties go to ground),
// the model variants staying model variants. Blocks are aligned to the tile, so tiles agree at their edges (each cell
// belongs to one block of one tile).
//
// The majority must not change where a unit that avoids steep slopes can go. Judged in a window of the block and Q
// cells round it, with the walkable levels that are not steep as open:
// - Barriers: a sheet that turns ground keeps each set of its steep levels (joined by their own links) as steep when
//   the set touches two open regions that the window keeps apart without it (a steep band between two terraces).
// - Passages: a sheet that turns steep keeps its ground levels as ground when a set of them (joined by their own
//   links) touches two open regions that the window keeps apart without them (a path up a slope, a ledge, a gap
//   between rocks). The set counts only after one erosion at its closed neighbours (steep, or ground turned steep):
//   a strip of a cell or two between steep faces is one the client slides off. A wall or a drop does not erode.
// The barriers are decided first, then the passages, each sheet in the order of its first cell with the classes as
// decided so far, so that two blocks never both drop the way each of them counted on in the other. A join outside the
// window is not seen; the cells of the neighbouring tiles count with their classes before the quantization.
// keptGround and keptSteep count the levels the passages and the barriers keep.
inline void quantSteep(Dump& d, int Q, long& ns, long& ng, long& keptGround, long& keptSteep)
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
    auto turnsSteep = [&](uint32_t k) { return vote[find(k)] > 0; };
    // walkable without steep slopes as decided so far: the classes before the quantization at first
    std::vector<uint8_t> openNow(nl, 0);
    for (uint32_t k = 0; k < nl; ++k)
        openNow[k] = d.levels[k].area() != A_NONE && !steepA(d.levels[k].area());
    // the steep levels of each sheet that turns ground and the ground levels of each sheet that turns steep, in the
    // order of their first level
    std::unordered_map<uint32_t, size_t> barrierIdx, passageIdx;
    std::vector<std::vector<uint32_t>> barrierOf, passageOf;
    std::vector<int> cellOf(nl, -1);
    for (int j = 0; j < own; ++j)
        for (int i = 0; i < own; ++i)
        {
            const int c = (i + b) + (j + b) * w;
            for (uint32_t k = d.start[c]; k < d.start[c + 1]; ++k)
            {
                cellOf[k] = c;
                const uint8_t a = d.levels[k].area();
                const bool st = turnsSteep(k);
                if (st ? !groundA(a) : !steepA(a))
                    continue;
                auto& idx = st ? passageIdx : barrierIdx;
                auto& of = st ? passageOf : barrierOf;
                auto it = idx.emplace(find(k), of.size()).first;
                if (it->second == of.size())
                    of.emplace_back();
                of[it->second].push_back(k);
            }
        }
    // the level linked to k in direction dir, inside the stage, or -1
    auto neighbour = [&](uint32_t k, int dir) -> int64_t {
        const int c = cellOf[k];
        const int x = (c % w) - b, z = (c / w) - b;
        const uint8_t nk = d.levels[k].con[dir];
        const int nx = x + dx[dir], nz = z + dz[dir];
        if (nk == 0xff || nx < -b || nz < -b || nx >= own + b || nz >= own + b)
            return -1;
        const int nc = (nx + b) + (nz + b) * w;
        const uint32_t q = d.start[nc] + nk;
        return q < d.start[nc + 1] ? (int64_t)q : -1;
    };
    std::vector<uint8_t> keep(nl, 0), inSet(nl, 0);
    std::unordered_map<uint32_t, uint32_t> wpar, spar;
    auto rootIn = [](std::unordered_map<uint32_t, uint32_t>& p, uint32_t x) {
        uint32_t r = x;
        while (p[r] != r)
            r = p[r];
        while (p[x] != r)
        {
            const uint32_t n = p[x];
            p[x] = r;
            x = n;
        }
        return r;
    };
    // Puts into joins the levels of set whose subset (joined by its own links) touches two open regions of the window
    // round the block of set's first level, the window's open levels outside sheet (which holds set) joined by their
    // links; returns whether any does.
    auto twoRegions = [&](const std::vector<uint32_t>& sheet, const std::vector<uint32_t>& set, std::vector<uint32_t>& joins) {
        const int c0 = cellOf[set[0]];
        const int bi = ((c0 % w) - b) / Q, bj = ((c0 / w) - b) / Q;
        const int x0 = std::max(-b, bi * Q - Q), x1 = std::min(own + b - 1, bi * Q + 2 * Q - 1);
        const int z0 = std::max(-b, bj * Q - Q), z1 = std::min(own + b - 1, bj * Q + 2 * Q - 1);
        for (uint32_t k : sheet)
            inSet[k] = 1;
        wpar.clear();
        for (int z = z0; z <= z1; ++z)
            for (int x = x0; x <= x1; ++x)
            {
                const int c = (x + b) + (z + b) * w;
                for (uint32_t k = d.start[c]; k < d.start[c + 1]; ++k)
                    if (!inSet[k] && openNow[k])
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
                        const uint32_t ra = rootIn(wpar, k), rb = rootIn(wpar, q);
                        if (ra != rb)
                            wpar[ra] = rb;
                    }
                }
            }
        spar.clear();
        for (uint32_t k : set)
            spar[k] = k;
        for (uint32_t k : set)
            for (int dir = 0; dir < 4; ++dir)
            {
                const int64_t q = neighbour(k, dir);
                if (q < 0 || !spar.count((uint32_t)q))
                    continue;
                const uint32_t ra = rootIn(spar, k), rb = rootIn(spar, (uint32_t)q);
                if (ra != rb)
                    spar[ra] = rb;
            }
        std::unordered_map<uint32_t, uint32_t> firstOf;
        std::unordered_map<uint32_t, uint8_t> two;
        for (uint32_t k : set)
        {
            const int c = cellOf[k];
            const int x = (c % w) - b, z = (c / w) - b;
            for (int dir = 0; dir < 4; ++dir)
            {
                const int64_t q = neighbour(k, dir);
                const int nx = x + dx[dir], nz = z + dz[dir];
                if (q < 0 || nx < x0 || nz < z0 || nx > x1 || nz > z1 || !wpar.count((uint32_t)q))
                    continue;
                const uint32_t sr = rootIn(spar, k), r = rootIn(wpar, (uint32_t)q);
                auto it = firstOf.emplace(sr, r).first;
                if (it->second != r)
                    two[sr] = 1;
            }
        }
        joins.clear();
        for (uint32_t k : set)
            if (two.count(rootIn(spar, k)))
                joins.push_back(k);
        for (uint32_t k : sheet)
            inSet[k] = 0;
        return !joins.empty();
    };
    std::vector<uint32_t> joins, core;
    for (const std::vector<uint32_t>& g : barrierOf)
    {
        twoRegions(g, g, joins);
        for (uint32_t k : joins)
            keep[k] = 1;
        keptSteep += (long)joins.size();
        for (uint32_t k : g)
            if (!keep[k])
                openNow[k] = 1;
    }
    std::unordered_map<uint32_t, uint8_t> inG;
    for (const std::vector<uint32_t>& g : passageOf)
    {
        // the ground eroded once at its closed neighbours
        inG.clear();
        for (uint32_t k : g)
            inG[k] = 1;
        core.clear();
        for (uint32_t k : g)
        {
            bool closed = false;
            for (int dir = 0; dir < 4 && !closed; ++dir)
            {
                const int64_t q = neighbour(k, dir);
                if (q < 0 || inG.count((uint32_t)q))
                    continue;
                const uint8_t a = d.levels[q].area();
                closed = !openNow[q] && (steepA(a) || groundA(a));
            }
            if (!closed)
                core.push_back(k);
        }
        const bool passage = !core.empty() && twoRegions(g, core, joins);
        for (uint32_t k : g)
        {
            if (passage)
                keep[k] = 1;
            else
                openNow[k] = 0;  // turns steep: the later sheets see it closed
        }
        if (passage)
            keptGround += (long)g.size();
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
                const bool st = turnsSteep(k);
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
