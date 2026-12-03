// The navigation grid's off-mesh report: for every line of offmesh.txt on a map, whether the grid links the line's two
// ends without it (a complete path with the off-mesh links switched off), and how long that way is, beside the way
// with the line. Written to REPORTDIR/NAME-offmesh.tsv after the map's tiles and index.
#include "NavGridEncoder.h"
#include "NavGridSearch.h"
#include <cmath>
#include <cstdio>
#include <vector>

using namespace NavGrid;

void NavGridOffMeshReport(const NavGridEncodeParams& P)
{
    struct Line
    {
        int n;
        float a[3], b[3], r;
    };
    std::vector<Line> lines;
    if (FILE* f = P.offMeshPath.empty() ? nullptr : fopen(P.offMeshPath.c_str(), "r"))
    {
        char buf[512];
        int n = 0;
        while (fgets(buf, sizeof(buf), f))
        {
            ++n;
            int mid, tx, ty;
            Line l;
            l.n = n;
            if (sscanf(buf, "%d %d,%d (%f %f %f) (%f %f %f) %f", &mid, &tx, &ty, &l.a[0], &l.a[1], &l.a[2], &l.b[0], &l.b[1], &l.b[2], &l.r) != 10)
                continue;
            if (mid == P.map)
                lines.push_back(l);
        }
        fclose(f);
    }
    if (lines.empty())
        return;
    MapData md;
    FileTerrain terr;
    terr.load(P.mapsDir, P.map);
    md.terr = &terr;
    if (md.loadIndex(P.outDir, P.name, true, false, nullptr) < 0)
        return;
    LocalCache cache(16384);
    View mb(md, cache);
    FILE* out = fopen((P.reportDir + "/" + P.name + "-offmesh.tsv").c_str(), "w");
    if (!out)
        return;
    fprintf(out, "line\tax\tay\taz\tbx\tby\tbz\tradius\tstraight\twithout_kind\twithout_length\twith_kind\twith_length\tverdict\n");
    static const char* kinds[9] = { "-", "complete", "-", "-", "incomplete", "-", "-", "-", "no path" };
    long linked = 0;
    for (const Line& l : lines)
    {
        const V3 a{ l.a[0], l.a[1], l.a[2] }, b{ l.b[0], l.b[1], l.b[2] };
        const float straight = std::sqrt((a.x - b.x) * (a.x - b.x) + (a.y - b.y) * (a.y - b.y) + (a.z - b.z) * (a.z - b.z));
        Searcher s;
        s.bind(mb);
        s.useOffMesh = false;
        s.find(a, b);
        const int k0 = s.kind;
        const float l0 = s.length;
        Searcher w;
        w.bind(mb);
        w.find(a, b);
        const bool ok = k0 == PK_NORMAL;
        linked += ok;
        fprintf(out, "%d\t%.2f\t%.2f\t%.2f\t%.2f\t%.2f\t%.2f\t%.1f\t%.1f\t%s\t%.1f\t%s\t%.1f\t%s\n", l.n, a.x, a.y, a.z, b.x, b.y, b.z, l.r, straight,
                kinds[k0 & 8 ? 8 : k0 & 7], l0, kinds[w.kind & 8 ? 8 : w.kind & 7], w.length,
                ok ? (l0 <= 1.5f * w.length + 5.0f ? "linked by the grid" : "linked by the grid, a longer way") : "not linked without the line");
    }
    fclose(out);
    printf("%s: off-mesh lines %zu, linked by the grid without the line %ld\n", P.name.c_str(), lines.size(), linked);
}
