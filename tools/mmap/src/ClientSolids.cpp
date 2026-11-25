#include "ClientSolids.h"

#include <algorithm>
#include <cmath>
#include <cstring>
#include <unordered_map>

namespace MMAP
{
    int cnSpawnLevel(const CnGrid& grid, float wx, float wy, float wz)
    {
        // the grid's x is the world's y, its z the world's x
        const int i = (int)std::floor((wy - grid.ox) / grid.cs), j = (int)std::floor((wx - grid.oz) / grid.cs);
        if (i < 0 || j < 0 || i >= grid.w || j >= grid.w)
            return -1;
        const int c = i + j * grid.w;
        int best = -1;
        float bd = 2.0f;
        for (uint32_t k = grid.start[c]; k < grid.start[c + 1]; ++k)
            if (std::fabs(grid.levels[k].t - wz) <= bd)
            {
                bd = std::fabs(grid.levels[k].t - wz);
                best = (int)k;
            }
        return best;
    }

    void cnSurvey(const CnWorld& world, const CnGrid& grid, const CnSurveyParams& p,
                  const std::vector<std::array<float, 3>>& spawns, std::string (*modelOf)(const void*, int), const void* modelCtx,
                  CnSurvey& out)
    {
        std::vector<int> area;
        const int na = grid.areas(area);
        std::vector<uint32_t> cellOf;
        grid.cells(cellOf);
        const int w = grid.w, b = p.border, n = w - 2 * b;
        const float cs = grid.cs;
        auto inside = [&](int i, int j) { return i >= b && j >= b && i < b + n && j < b + n; };
        auto worldOf = [&](uint32_t k) -> std::array<float, 3>
        {
            const int c = (int)cellOf[k];
            return { grid.oz + (c / w + 0.5f) * cs, grid.ox + (c % w + 0.5f) * cs, grid.levels[k].t };
        };

        out.nLevels = (uint32_t)grid.levels.size();
        out.nAreas = na;
        out.interior.assign(na, 0);
        out.ups.assign(na, 0);
        out.tested.assign(na, 0);
        out.spawns.assign(na, 0);
        out.point.assign(na, { 0, 0, 0 });
        out.model.assign(na, -1);
        out.models.clear();
        out.edges.clear();
        out.ring.clear();
        out.spawnAt.clear();

        std::vector<uint8_t> hasPoint(na, 0);
        for (uint32_t k = 0; k < out.nLevels; ++k)
        {
            const int c = (int)cellOf[k];
            const int a = area[k];
            if (inside(c % w, c / w))
            {
                ++out.interior[a];
                if (!hasPoint[a])
                {
                    hasPoint[a] = 1;
                    out.point[a] = worldOf(k);
                }
            }
        }
        for (uint32_t k = 0; k < out.nLevels; ++k)
            if (!hasPoint[area[k]])
            {
                hasPoint[area[k]] = 1;
                out.point[area[k]] = worldOf(k);
            }

        // up to `samples` levels spread over each area's levels in the tile's own cells
        std::vector<uint32_t> seen(na, 0);
        std::vector<uint8_t> next(na, 0);
        std::unordered_map<std::string, int> modelIds;
        for (uint32_t k = 0; k < out.nLevels; ++k)
        {
            const int c = (int)cellOf[k];
            if (!inside(c % w, c / w))
                continue;
            const int a = area[k];
            const uint32_t total = out.interior[a];
            if (total > p.maxSampled)
                continue;
            const uint32_t ns = std::min<uint32_t>((uint32_t)p.samples, total);
            if (next[a] < ns && seen[a] == (uint32_t)((uint64_t)next[a] * total / ns))
            {
                ++next[a];
                ++out.tested[a];
                int tri;
                const float x = grid.ox + (c % w + 0.5f) * cs, z = grid.oz + (c / w + 0.5f) * cs;
                if (world.underBack(x, grid.levels[k].t + world.cfg.height * 0.5f, z, p.rayLen, tri))
                {
                    ++out.ups[a];
                    if (out.model[a] < 0 && modelOf)
                    {
                        const std::string nm = modelOf(modelCtx, world.tris[tri].src);
                        auto it = modelIds.emplace(nm, (int)out.models.size());
                        if (it.second)
                            out.models.push_back(nm);
                        out.model[a] = it.first->second;
                    }
                }
            }
            ++seen[a];
        }

        for (const CnGrid::OneWay& o : grid.oneway)
        {
            const int a1 = area[o.a], a2 = area[o.b];
            if (a1 == a2)
                continue;
            if (o.f)
                out.edges.push_back({ a1, a2 });
            if (o.g)
                out.edges.push_back({ a2, a1 });
        }
        std::sort(out.edges.begin(), out.edges.end());
        out.edges.erase(std::unique(out.edges.begin(), out.edges.end()), out.edges.end());

        // the cells just outside the tile and the tile's last cells: the neighbour tiles' grids hold them too
        auto ringCell = [&](int i, int j)
        {
            const int c = i + j * w;
            const int32_t gi = (int32_t)std::lround((grid.ox + (i + 0.5f) * cs) / cs - 0.5f);
            const int32_t gj = (int32_t)std::lround((grid.oz + (j + 0.5f) * cs) / cs - 0.5f);
            for (uint32_t k = grid.start[c]; k < grid.start[c + 1]; ++k)
                out.ring.push_back({ gi, gj, grid.levels[k].t, area[k] });
        };
        const int lines[2] = { b - 1, b + n - 1 };
        for (int q = 0; q < 2; ++q)
            for (int t = 0; t < w; ++t)
            {
                ringCell(lines[q], t);
                if (t != lines[0] && t != lines[1])
                    ringCell(t, lines[q]);
            }

        for (const std::array<float, 3>& s : spawns)
        {
            const int i = (int)std::floor((s[1] - grid.ox) / cs), j = (int)std::floor((s[0] - grid.oz) / cs);
            if (!inside(i, j))
                continue;
            const int k = cnSpawnLevel(grid, s[0], s[1], s[2]);
            if (k < 0)
                continue;
            ++out.spawns[area[k]];
            out.spawnAt.push_back({ area[k], s[0], s[1], s[2] });
        }
    }

    void cnJoinSolids(uint32_t mapId, std::vector<CnSurvey>& surveys, float cellArea, float seedArea, FILE* f, CnMapSolids& out)
    {
        std::sort(surveys.begin(), surveys.end(), [](const CnSurvey& a, const CnSurvey& b)
        {
            return cnTileKey(a.tileX, a.tileY) < cnTileKey(b.tileX, b.tileY);
        });
        const size_t ns = surveys.size();
        std::vector<int> base(ns + 1, 0);
        for (size_t s = 0; s < ns; ++s)
            base[s + 1] = base[s] + surveys[s].nAreas;
        const int nn = base[ns];
        std::vector<int> par(nn);
        for (int i = 0; i < nn; ++i)
            par[i] = i;
        auto find = [&](int a)
        {
            while (par[a] != a)
            {
                par[a] = par[par[a]];
                a = par[a];
            }
            return a;
        };
        auto unite = [&](int a, int b)
        {
            a = find(a);
            b = find(b);
            if (a != b)
                par[std::max(a, b)] = std::min(a, b);
        };

        // the same level in two tiles' grids: same cell, same height
        struct Entry { uint64_t key; float t; int node; uint32_t s; };
        std::vector<Entry> all;
        size_t total = 0;
        for (size_t s = 0; s < ns; ++s)
            total += surveys[s].ring.size();
        all.reserve(total);
        for (size_t s = 0; s < ns; ++s)
        {
            for (const CnSurvey::Ring& r : surveys[s].ring)
                all.push_back({ (uint64_t)(uint32_t)r.gi << 32 | (uint32_t)r.gj, r.t, base[s] + r.area, (uint32_t)s });
            std::vector<CnSurvey::Ring>().swap(surveys[s].ring);
        }
        std::sort(all.begin(), all.end(), [](const Entry& a, const Entry& b)
        {
            if (a.key != b.key) return a.key < b.key;
            if (a.t != b.t) return a.t < b.t;
            return a.s < b.s;
        });
        long matched = 0;
        for (size_t i = 0; i < all.size(); ++i)
            for (size_t j = i + 1; j < all.size() && all[j].key == all[i].key && all[j].t - all[i].t <= 0.01f; ++j)
                if (all[j].s != all[i].s)
                {
                    unite(all[i].node, all[j].node);
                    ++matched;
                }
        std::vector<Entry>().swap(all);

        // the joined areas
        std::vector<int> root(nn);
        for (int i = 0; i < nn; ++i)
            root[i] = find(i);
        std::vector<uint64_t> levels(nn, 0);
        std::vector<uint32_t> ups(nn, 0), tested(nn, 0), spawns(nn, 0), tiles(nn, 0);
        for (size_t s = 0; s < ns; ++s)
            for (int a = 0; a < surveys[s].nAreas; ++a)
            {
                const int r = root[base[s] + a];
                levels[r] += surveys[s].interior[a];
                ups[r] += surveys[s].ups[a];
                tested[r] += surveys[s].tested[a];
                spawns[r] += surveys[s].spawns[a];
                if (surveys[s].interior[a])
                    ++tiles[r];
            }
        auto under = [&](int r) { return tested[r] > 0 && ups[r] == tested[r]; };
        std::vector<std::vector<int>> fwd(nn), bwd(nn);
        long nEdges = 0;
        for (size_t s = 0; s < ns; ++s)
            for (const std::pair<int, int>& e : surveys[s].edges)
            {
                const int a = root[base[s] + e.first], b = root[base[s] + e.second];
                if (a == b)
                    continue;
                fwd[a].push_back(b);
                bwd[b].push_back(a);
                ++nEdges;
            }
        // the play area: every joined area of at least seedArea that is not under a model's back
        std::vector<uint8_t> reached(nn, 0), toSeed(nn, 0);
        std::vector<int> stack;
        long nSeeds = 0;
        for (int r = 0; r < nn; ++r)
            if (root[r] == r && levels[r] * cellArea >= seedArea && !under(r))
            {
                reached[r] = toSeed[r] = 1;
                stack.push_back(r);
                ++nSeeds;
            }
        std::vector<int> seeds(stack);
        while (!stack.empty())
        {
            const int a = stack.back();
            stack.pop_back();
            for (int b : fwd[a])
                if (!reached[b])
                {
                    reached[b] = 1;
                    stack.push_back(b);
                }
        }
        stack.swap(seeds);
        while (!stack.empty())
        {
            const int a = stack.back();
            stack.pop_back();
            for (int b : bwd[a])
                if (!toSeed[b])
                {
                    toSeed[b] = 1;
                    stack.push_back(b);
                }
        }
        std::vector<uint8_t> cls(nn, 0);
        uint64_t lvReached = 0, lvLeave = 0, lvIsolated = 0, lvDrop = 0, lvSpawnKept = 0;
        long nDrop = 0, nSpawnKept = 0;
        for (int r = 0; r < nn; ++r)
        {
            if (root[r] != r)
                continue;
            if (reached[r])
            {
                lvReached += levels[r];
                continue;
            }
            uint8_t c = toSeed[r] ? CS_LEAVEONLY : CS_ISOLATED;
            (toSeed[r] ? lvLeave : lvIsolated) += levels[r];
            if (under(r))
                c |= CS_UNDER;
            if (spawns[r])
                c |= CS_SPAWN;
            if (under(r) && !spawns[r])
            {
                c |= CS_DROP;
                lvDrop += levels[r];
                ++nDrop;
            }
            else if (under(r))
            {
                lvSpawnKept += levels[r];
                ++nSpawnKept;
            }
            cls[r] = c;
        }

        if (f)
        {
            fprintf(f, "# solid-model rule, map %u: T tileX tileY levels areas (file MMM, tileY, tileX); D area class levels x y z model\n"
                       "# (class bits: 1 leave-only, 2 isolated, 4 under, 8 dropped, 16 spawn; areas of class 0 are reached);\n"
                       "# J joined-area class levels yd2 ups tested spawns tiles x y z model (not reached and under);\n"
                       "# P x y z class joined-area (a creature spawn in a not reached area under a model's back)\n", mapId);
            fprintf(f, "S %u tiles %zu areas %d edges %ld ringmatches %ld seeds %ld levels reached %llu leaveonly %llu isolated %llu "
                       "dropped %llu in %ld areas, spawn-kept %llu in %ld areas\n",
                    mapId, ns, nn, nEdges, matched, nSeeds, (unsigned long long)lvReached, (unsigned long long)lvLeave,
                    (unsigned long long)lvIsolated, (unsigned long long)lvDrop, nDrop, (unsigned long long)lvSpawnKept, nSpawnKept);
        }
        printf("[Map %03u] SOLIDS tiles %zu areas %d seeds %ld levels reached %llu leaveonly %llu isolated %llu dropped %llu in %ld areas, spawn-kept %llu in %ld areas\n",
               mapId, ns, nn, nSeeds, (unsigned long long)lvReached, (unsigned long long)lvLeave, (unsigned long long)lvIsolated,
               (unsigned long long)lvDrop, nDrop, (unsigned long long)lvSpawnKept, nSpawnKept);

        out.clear();
        std::vector<uint8_t> logged(f ? nn : 0, 0);
        for (size_t s = 0; s < ns; ++s)
        {
            const CnSurvey& sv = surveys[s];
            CnTileSolids& t = out[cnTileKey(sv.tileX, sv.tileY)];
            t.nLevels = sv.nLevels;
            t.nAreas = sv.nAreas;
            t.cls.assign(sv.nAreas, 0);
            for (int a = 0; a < sv.nAreas; ++a)
                t.cls[a] = cls[root[base[s] + a]];
            if (!f)
                continue;
            fprintf(f, "T %u %u %u %d\n", sv.tileX, sv.tileY, sv.nLevels, sv.nAreas);
            for (int a = 0; a < sv.nAreas; ++a)
                if (t.cls[a])
                    fprintf(f, "D %d %d %u %.2f %.2f %.2f %s\n", a, t.cls[a], sv.interior[a], sv.point[a][0], sv.point[a][1], sv.point[a][2],
                            sv.model[a] >= 0 ? sv.models[sv.model[a]].c_str() : "-");
        }
        if (f)
        {
            for (size_t s = 0; s < ns; ++s)
            {
                const CnSurvey& sv = surveys[s];
                for (int a = 0; a < sv.nAreas; ++a)
                {
                    const int r = root[base[s] + a];
                    if (!(cls[r] & CS_UNDER) || logged[r] || !sv.interior[a])
                        continue;
                    logged[r] = 1;
                    fprintf(f, "J %d %d %llu %.1f %u %u %u %u %.2f %.2f %.2f %s\n", r, cls[r], (unsigned long long)levels[r],
                            levels[r] * cellArea, ups[r], tested[r], spawns[r], tiles[r], sv.point[a][0], sv.point[a][1], sv.point[a][2],
                            sv.model[a] >= 0 ? sv.models[sv.model[a]].c_str() : "-");
                }
            }
            for (size_t s = 0; s < ns; ++s)
                for (const CnSurvey::Spawn& sp : surveys[s].spawnAt)
                {
                    const int r = root[base[s] + sp.area];
                    if (cls[r] & CS_UNDER)
                        fprintf(f, "P %.3f %.3f %.3f %d %d\n", sp.x, sp.y, sp.z, cls[r], r);
                }
        }
    }
}
