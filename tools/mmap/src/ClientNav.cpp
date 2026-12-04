#include "ClientNav.h"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdlib>
#include <cstring>
#include <unordered_set>

namespace MMAP
{
    namespace
    {
        // A point of the footprint frame: u along the centre segment, y up, p across.
        struct P3 { float u, y, p; };

        int clipPoly(const P3* in, int n, P3* out, float a, float b, float c)
        {
            // keeps a*u + b*p + c >= 0
            int m = 0;
            for (int i = 0; i < n; ++i)
            {
                const P3& P = in[i];
                const P3& Q = in[(i + 1) % n];
                const float fp = a * P.u + b * P.p + c;
                const float fq = a * Q.u + b * Q.p + c;
                if (fp >= 0)
                    out[m++] = P;
                if ((fp >= 0) != (fq >= 0))
                {
                    const float t = fp / (fp - fq);
                    out[m++] = { P.u + (Q.u - P.u) * t, P.y + (Q.y - P.y) * t, P.p + (Q.p - P.p) * t };
                }
            }
            return m;
        }

        inline double nowSec()
        {
            return std::chrono::duration<double>(std::chrono::steady_clock::now().time_since_epoch()).count();
        }
    }

    void CnWorld::build(const float* verts, const int* triIdx, int ntris, const uint8_t* flags, const uint8_t* cls,
                        float minx, float minz, float maxx, float maxz)
    {
        tris.clear();
        tris.reserve(ntris);
        for (int i = 0; i < ntris; ++i)
        {
            const int* t = &triIdx[i * 3];
            if (t[0] == t[1] && t[1] == t[2])
                continue;  // removed triangle
            CnTri tr;
            for (int k = 0; k < 3; ++k)
                for (int c = 0; c < 3; ++c)
                    tr.v[k * 3 + c] = verts[t[k] * 3 + c];
            const float e0[3] = { tr.v[3] - tr.v[0], tr.v[4] - tr.v[1], tr.v[5] - tr.v[2] };
            const float e1[3] = { tr.v[6] - tr.v[0], tr.v[7] - tr.v[1], tr.v[8] - tr.v[2] };
            float n[3] = { e0[1] * e1[2] - e0[2] * e1[1], e0[2] * e1[0] - e0[0] * e1[2], e0[0] * e1[1] - e0[1] * e1[0] };
            const float len = std::sqrt(n[0] * n[0] + n[1] * n[1] + n[2] * n[2]);
            if (!(len > 1e-9f))
                continue;  // degenerate
            for (int c = 0; c < 3; ++c)
            {
                tr.n[c] = n[c] / len;
                tr.bmin[c] = std::min(tr.v[c], std::min(tr.v[3 + c], tr.v[6 + c]));
                tr.bmax[c] = std::max(tr.v[c], std::max(tr.v[3 + c], tr.v[6 + c]));
            }
            if (tr.bmax[0] < minx || tr.bmin[0] > maxx || tr.bmax[2] < minz || tr.bmin[2] > maxz)
                continue;
            tr.flags = flags[i];
            tr.cls = cls[i];
            tr.src = i;
            tris.push_back(tr);
        }

        m_gminx = minx;
        m_gminz = minz;
        m_gw = std::max(1, (int)std::ceil((maxx - minx) / m_bucket));
        m_gh = std::max(1, (int)std::ceil((maxz - minz) / m_bucket));
        std::vector<int> count(m_gw * m_gh + 1, 0);
        auto range = [&](const CnTri& t, int& x0, int& x1, int& z0, int& z1)
        {
            x0 = std::max(0, (int)std::floor((t.bmin[0] - m_gminx) / m_bucket));
            x1 = std::min(m_gw - 1, (int)std::floor((t.bmax[0] - m_gminx) / m_bucket));
            z0 = std::max(0, (int)std::floor((t.bmin[2] - m_gminz) / m_bucket));
            z1 = std::min(m_gh - 1, (int)std::floor((t.bmax[2] - m_gminz) / m_bucket));
        };
        for (const CnTri& t : tris)
        {
            int x0, x1, z0, z1;
            range(t, x0, x1, z0, z1);
            for (int z = z0; z <= z1; ++z)
                for (int x = x0; x <= x1; ++x)
                    ++count[x + z * m_gw];
        }
        m_start.assign(m_gw * m_gh + 1, 0);
        for (int i = 0; i < m_gw * m_gh; ++i)
            m_start[i + 1] = m_start[i] + count[i];
        m_items.assign(m_start.back(), 0);
        std::vector<int> fill(m_start.begin(), m_start.end() - 1);
        for (int i = 0; i < (int)tris.size(); ++i)
        {
            int x0, x1, z0, z1;
            range(tris[i], x0, x1, z0, z1);
            for (int z = z0; z <= z1; ++z)
                for (int x = x0; x <= x1; ++x)
                    m_items[fill[x + z * m_gw]++] = i;
        }
        m_stamp.assign(tris.size(), 0);
        m_stampId = 0;
    }

    void CnWorld::query(float minx, float minz, float maxx, float maxz, std::vector<int>& out) const
    {
        out.clear();
        if (++m_stampId == 0)
        {
            std::fill(m_stamp.begin(), m_stamp.end(), 0);
            m_stampId = 1;
        }
        const int x0 = std::max(0, (int)std::floor((minx - m_gminx) / m_bucket));
        const int x1 = std::min(m_gw - 1, (int)std::floor((maxx - m_gminx) / m_bucket));
        const int z0 = std::max(0, (int)std::floor((minz - m_gminz) / m_bucket));
        const int z1 = std::min(m_gh - 1, (int)std::floor((maxz - m_gminz) / m_bucket));
        for (int z = z0; z <= z1; ++z)
            for (int x = x0; x <= x1; ++x)
                for (int k = m_start[x + z * m_gw], e = m_start[x + z * m_gw + 1]; k < e; ++k)
                {
                    const int i = m_items[k];
                    if (m_stamp[i] == m_stampId)
                        continue;
                    m_stamp[i] = m_stampId;
                    const CnTri& t = tris[i];
                    if (t.bmax[0] < minx || t.bmin[0] > maxx || t.bmax[2] < minz || t.bmin[2] > maxz)
                        continue;
                    out.push_back(i);
                }
        std::sort(out.begin(), out.end());  // deterministic order
    }

    bool CnWorld::footprint(const CnTri& t, float ax, float az, float bx, float bz, float r,
                            float& lo, float& hi, float& s, bool* edge) const
    {
        // Frame: u along the segment (x unless the segment runs along z), p across, origin at the
        // segment's lower end.
        const bool alongZ = (ax == bx) && (az != bz);
        float a0x = ax, a0z = az, L;
        if (alongZ)
        {
            if (bz < az) { a0z = bz; }
            L = std::fabs(bz - az);
        }
        else
        {
            if (bx < ax) { a0x = bx; }
            L = std::fabs(bx - ax);
        }
        P3 poly[16], tmp[16];
        for (int k = 0; k < 3; ++k)
        {
            const float* v = &t.v[k * 3];
            if (alongZ)
                poly[k] = { v[2] - a0z, v[1], v[0] - a0x };
            else
                poly[k] = { v[0] - a0x, v[1], v[2] - a0z };
        }
        P3 tri[3] = { poly[0], poly[1], poly[2] };
        int n = 3;
        n = clipPoly(poly, n, tmp, 1, 0, r);       // u >= -r
        if (n < 1) return false;
        n = clipPoly(tmp, n, poly, -1, 0, L + r);  // u <= L + r
        if (n < 1) return false;
        n = clipPoly(poly, n, tmp, 0, 1, r);       // p >= -r
        if (n < 1) return false;
        n = clipPoly(tmp, n, poly, 0, -1, r);      // p <= r
        if (n < 1) return false;

        const float cone = cfg.cone;
        auto dist = [L](float u, float p)
        {
            float du = std::max(std::max(-u, u - L), 0.0f);
            return std::max(du, std::fabs(p));
        };
        float best = -1e30f, bestY = 0, bestU = 0, bestP = 0, minY = 1e30f;
        auto consider = [&](float u, float y, float p)
        {
            const float val = y - cone * dist(u, p);
            if (val > best) { best = val; bestY = y; bestU = u; bestP = p; }
        };
        for (int i = 0; i < n; ++i)
        {
            consider(poly[i].u, poly[i].y, poly[i].p);
            minY = std::min(minY, poly[i].y);
        }
        // the creases of the distance function: u = 0, u = L, p = 0 and the diagonals at both ends
        const float planes[7][3] = {
            { 1, 0, 0 }, { 0, 1, 0 }, { 1, -1, 0 }, { 1, 1, 0 },
            { 1, 0, -L }, { 1, -1, -L }, { 1, 1, -L },
        };
        const int nplanes = L > 0 ? 7 : 4;
        for (int i = 0; i < n; ++i)
        {
            const P3& A = poly[i];
            const P3& B = poly[(i + 1) % n];
            for (int k = 0; k < nplanes; ++k)
            {
                const float fa = planes[k][0] * A.u + planes[k][1] * A.p + planes[k][2];
                const float fb = planes[k][0] * B.u + planes[k][1] * B.p + planes[k][2];
                if ((fa < 0 && fb > 0) || (fa > 0 && fb < 0))
                {
                    const float q = fa / (fa - fb);
                    consider(A.u + (B.u - A.u) * q, A.y + (B.y - A.y) * q, A.p + (B.p - A.p) * q);
                }
            }
        }
        // the vertical crease lines at both ends of the segment, where they cross the triangle
        const float d1u = tri[1].u - tri[0].u, d1p = tri[1].p - tri[0].p;
        const float d2u = tri[2].u - tri[0].u, d2p = tri[2].p - tri[0].p;
        const float det = d1u * d2p - d2u * d1p;
        if (std::fabs(det) > 1e-9f)
        {
            for (int e = 0; e < (L > 0 ? 2 : 1); ++e)
            {
                const float pu = e ? L : 0.0f, pp = 0.0f;
                const float qu = pu - tri[0].u, qp = pp - tri[0].p;
                const float b1 = (qu * d2p - d2u * qp) / det;
                const float b2 = (d1u * qp - qu * d1p) / det;
                if (b1 >= -1e-6f && b2 >= -1e-6f && b1 + b2 <= 1 + 1e-6f)
                    consider(pu, tri[0].y + b1 * (tri[1].y - tri[0].y) + b2 * (tri[2].y - tri[0].y), pp);
            }
        }
        lo = minY - cfg.height;
        hi = best;
        s = bestY;
        if (edge)
        {
            // is the contact point on one of the triangle's edges?
            *edge = false;
            for (int k = 0; k < 3 && !*edge; ++k)
            {
                const P3& A = tri[k];
                const P3& B = tri[(k + 1) % 3];
                const float e[3] = { B.u - A.u, B.y - A.y, B.p - A.p };
                const float q[3] = { bestU - A.u, bestY - A.y, bestP - A.p };
                const float ee = e[0] * e[0] + e[1] * e[1] + e[2] * e[2];
                float w = ee > 0 ? (q[0] * e[0] + q[1] * e[1] + q[2] * e[2]) / ee : 0;
                w = std::min(1.0f, std::max(0.0f, w));
                const float d[3] = { q[0] - e[0] * w, q[1] - e[1] * w, q[2] - e[2] * w };
                if (d[0] * d[0] + d[1] * d[1] + d[2] * d[2] < 1e-6f)
                    *edge = true;
            }
        }
        return true;
    }

    bool CnWorld::heightAt(const CnTri& t, float x, float z, float& y) const
    {
        const float* a = &t.v[0];
        const float* b = &t.v[3];
        const float* c = &t.v[6];
        const float d1x = b[0] - a[0], d1z = b[2] - a[2], d2x = c[0] - a[0], d2z = c[2] - a[2];
        const float det = d1x * d2z - d2x * d1z;
        if (std::fabs(det) < 1e-9f)
            return false;
        const float qx = x - a[0], qz = z - a[2];
        const float u = (qx * d2z - d2x * qz) / det;
        const float v = (d1x * qz - qx * d1z) / det;
        if (u < -1e-5f || v < -1e-5f || u + v > 1 + 1e-5f)
            return false;
        y = a[1] + u * (b[1] - a[1]) + v * (c[1] - a[1]);
        return true;
    }

    void CnWorld::hitsAt(float x, float z, std::vector<CnHit>& out) const
    {
        out.clear();
        const float r = cfg.radius - cfg.contact;
        static thread_local std::vector<int> cand;
        query(x - r, z - r, x + r, z + r, cand);
        for (int i : cand)
        {
            CnHit h;
            if (footprint(tris[i], x, z, x, z, r, h.lo, h.hi, h.s, &h.edge))
            {
                h.tri = i;
                out.push_back(h);
            }
        }
    }

    int CnWorld::rayFirst(const float* o, const float* d, float maxLen, float& tBest, bool skipTerrain) const
    {
        const float e[3] = { o[0] + d[0] * maxLen, o[1] + d[1] * maxLen, o[2] + d[2] * maxLen };
        static thread_local std::vector<int> cand;
        query(std::min(o[0], e[0]), std::min(o[2], e[2]), std::max(o[0], e[0]), std::max(o[2], e[2]), cand);
        int best = -1;
        tBest = maxLen;
        for (int i : cand)
        {
            const CnTri& T = tris[i];
            if (skipTerrain && (T.flags & CN_TERRAIN))
                continue;
            // Moeller and Trumbore, in double precision for the determinant and the barycentric weights
            const float* a = &T.v[0];
            const float e1[3] = { T.v[3] - a[0], T.v[4] - a[1], T.v[5] - a[2] };
            const float e2[3] = { T.v[6] - a[0], T.v[7] - a[1], T.v[8] - a[2] };
            const float p[3] = { d[1] * e2[2] - d[2] * e2[1], d[2] * e2[0] - d[0] * e2[2], d[0] * e2[1] - d[1] * e2[0] };
            const double det = (double)e1[0] * p[0] + (double)e1[1] * p[1] + (double)e1[2] * p[2];
            if (std::fabs(det) < 1e-12)
                continue;
            const double inv = 1.0 / det;
            const float sv[3] = { o[0] - a[0], o[1] - a[1], o[2] - a[2] };
            const double u = ((double)sv[0] * p[0] + (double)sv[1] * p[1] + (double)sv[2] * p[2]) * inv;
            if (u < 0 || u > 1)
                continue;
            const float q[3] = { sv[1] * e1[2] - sv[2] * e1[1], sv[2] * e1[0] - sv[0] * e1[2], sv[0] * e1[1] - sv[1] * e1[0] };
            const double v = ((double)d[0] * q[0] + (double)d[1] * q[1] + (double)d[2] * q[2]) * inv;
            if (v < 0 || u + v > 1)
                continue;
            const double t = ((double)e2[0] * q[0] + (double)e2[1] * q[1] + (double)e2[2] * q[2]) * inv;
            if (t > 1e-4 && t < tBest)
            {
                tBest = (float)t;
                best = i;
            }
        }
        return best;
    }

    bool CnWorld::underBack(float x, float y, float z, float maxLen, int& tri) const
    {
        static const float up[3] = { 0, 1, 0 };
        const float o[3] = { x, y, z };
        float t;
        tri = rayFirst(o, up, maxLen, t, true);
        return tri >= 0 && tris[tri].n[1] > 0;
    }

    void CnWorld::levelsAt(float x, float z, const std::vector<CnHit>& hits, std::vector<CnLevel>& out) const
    {
        out.clear();
        const float tol = cfg.contact;
        static thread_local std::vector<float> cand;
        cand.clear();
        // The terrain is one surface per column: the body rests on it only at its top (the
        // one-sided terrain would let a body stand inside a hill, where nothing gets).
        float terrainTop = -1e30f;
        for (const CnHit& h : hits)
            if (tris[h.tri].flags & CN_TERRAIN)
                terrainTop = std::max(terrainTop, h.hi);
        for (const CnHit& h : hits)
        {
            const CnTri& t = tris[h.tri];
            if (!(t.flags & CN_SUPPORT) || !(t.n[1] > 1e-5f) || t.cls == CN_NONE)
                continue;
            if ((t.flags & CN_TERRAIN) && h.hi < terrainTop - tol)
                continue;
            cand.push_back(h.hi);
        }
        std::sort(cand.begin(), cand.end(), [](float a, float b) { return a > b; });
        const float minGap = 0.12f;
        for (float lv : cand)
        {
            if (!out.empty() && out.back().t - lv < minGap)
                continue;
            bool blocked = false;
            const float cy = lv + cfg.height * 0.5f;
            for (const CnHit& h : hits)
            {
                if (!(h.lo + tol < lv && lv < h.hi - tol))
                    continue;
                const CnTri& t = tris[h.tri];
                // A wall blocks a body whose centre lies in front of it (one-sided, as the client); a
                // floor or ceiling through the body blocks from either side, so that no level lies
                // inside a model or under a floor within the body's height.
                const float d = t.n[0] * (x - t.v[0]) + t.n[1] * (cy - t.v[1]) + t.n[2] * (z - t.v[2]);
                if (d > 0 || std::fabs(t.n[1]) >= cfg.flatFace)
                {
                    blocked = true;
                    break;
                }
            }
            if (blocked)
                continue;
            CnLevel L;
            L.t = lv;
            L.s = -1e30f;
            L.cls = CN_NONE;
            L.terrain = 0;
            for (const CnHit& h : hits)
            {
                const CnTri& t = tris[h.tri];
                if (!(t.flags & CN_SUPPORT) || !(t.n[1] > 1e-5f) || t.cls == CN_NONE)
                    continue;
                if (std::fabs(h.hi - lv) > cfg.supportTol)
                    continue;
                const float sm = h.edge ? std::max(h.s, lv) : lv;
                if (t.cls > L.cls || (t.cls == L.cls && sm > L.s))
                {
                    L.cls = t.cls;
                    L.s = sm;
                    L.terrain = (t.flags & CN_TERRAIN) ? 1 : 0;
                }
            }
            if (L.cls == CN_NONE)
                continue;
            // A body resting on an edge with its foot pyramid hangs over whatever lies under its feet.
            // Keep such a level only where a face lies within a step under the feet (the edge zone of a
            // step); over a drop the body slides off.
            if (L.s > lv + tol)
            {
                float below = -1e30f;
                for (const CnHit& h : hits)
                {
                    const CnTri& t = tris[h.tri];
                    if (!(t.n[1] > 1e-5f))
                        continue;
                    float y;
                    if (heightAt(t, x, z, y) && y <= lv + tol)
                        below = std::max(below, y);
                }
                if (lv - below > cfg.stepOther)
                    continue;
            }
            std::memset(L.con, 0xff, sizeof(L.con));
            out.push_back(L);
        }
    }

    bool CnWorld::move(float cx, float cz, const std::vector<CnHit>& hc, const CnLevel& a,
                       float nx, float nz, const std::vector<CnHit>& hn, const CnLevel& b) const
    {
        const float liftMax = cfg.stepLift;
        const float tol = cfg.contact;
        const float dx = nx - cx, dz = nz - cz;
        const float dl = std::sqrt(dx * dx + dz * dz);
        const float dir[2] = { dx / dl, dz / dl };
        const float r = cfg.radius - cfg.contact;
        // the horizontal sweep at feet height y: the first face met from the front, or -1
        auto sweepAt = [&](float y) -> int
        {
            auto sweepBlocks = [&](const CnHit* startHit, int tri) -> bool
            {
                const CnTri& t = tris[tri];
                if (!(t.n[0] * dir[0] + t.n[2] * dir[1] < -1e-5f))
                    return false;
                if (startHit && startHit->lo + tol < y && y < startHit->hi - tol)
                    return false;  // already overlapping at the start
                float lo, hi, s;
                if (!footprint(t, cx, cz, nx, nz, r, lo, hi, s))
                    return false;
                return lo + tol < y && y < hi - tol;
            };
            for (const CnHit& h : hc)
                if (sweepBlocks(&h, h.tri))
                    return h.tri;
            for (const CnHit& h : hn)
            {
                bool inC = false;
                for (const CnHit& g : hc)
                    if (g.tri == h.tri) { inC = true; break; }
                if (!inC && sweepBlocks(nullptr, h.tri))
                    return h.tri;
            }
            return -1;
        };
        // the settle at the end from feet height y down to b: the first face that looks up above b, or -1
        auto settleFrom = [&](float y) -> int
        {
            for (const CnHit& h : hn)
            {
                const CnTri& t = tris[h.tri];
                if (!(t.n[1] > 1e-5f))
                    continue;
                if (h.lo + tol < y && h.hi - tol > b.t && !(h.lo + tol < y && y < h.hi - tol))
                    return h.tri;
            }
            return -1;
        };
        const float ymax = std::max(a.t, b.t) + cfg.lift;
        // lift at the start: blocked by faces whose front looks down
        for (const CnHit& h : hc)
        {
            const CnTri& t = tris[h.tri];
            if (!(t.n[1] < -1e-5f))
                continue;
            if (h.lo + tol < ymax && h.hi - tol > a.t && !(h.lo + tol < a.t && a.t < h.hi - tol))
                return false;
        }
        // horizontal sweep at ymax
        if (sweepAt(ymax) >= 0)
        {
            if (!(liftMax > 0))
                return false;
            // The client's step. A face that stops the walk makes the client lift the body by up to its
            // step and sweep on at that height (benilla-re's climb.md), so a body clears a log or a lip whose
            // crest inside the swept footprint lies higher than both cell levels. The lift stops at the first
            // face above that looks down; the step is the pair's riser limit, at most cfg.stepLift.
            float yl = a.t + std::min(liftMax, stepLimit(a, b));
            for (const CnHit& h : hc)
            {
                const CnTri& t = tris[h.tri];
                if (!(t.n[1] < -1e-5f))
                    continue;
                if (h.lo + tol < a.t && a.t < h.hi - tol)
                    continue;  // already overlapping at the start
                if (h.hi - tol > a.t && h.lo - tol < yl)
                    yl = h.lo - tol;
            }
            if (yl <= ymax)
                return false;
            if (sweepAt(yl) >= 0)
                return false;
            return settleFrom(yl) < 0;
        }
        // settle at the end: blocked by faces whose front looks up, above the target level
        return settleFrom(ymax) < 0;
    }

    bool CnWorld::freeAt(float x, float zc, const std::vector<CnHit>& hits, float y) const
    {
        const float tol = cfg.contact;
        const float cy = y + cfg.height * 0.5f;
        for (const CnHit& h : hits)
        {
            if (!(h.lo + tol < y && y < h.hi - tol))
                continue;
            const CnTri& t = tris[h.tri];
            const float d = t.n[0] * (x - t.v[0]) + t.n[1] * (cy - t.v[1]) + t.n[2] * (zc - t.v[2]);
            if (d > 0 || std::fabs(t.n[1]) >= cfg.flatFace)
                return false;
        }
        return true;
    }

    bool CnWorld::swimMove(float cx, float cz, const std::vector<CnHit>& hc, const CnLevel& a,
                           float nx, float nz, const std::vector<CnHit>& hn, const CnLevel& b, float z,
                           const std::vector<CnMid>* mid, bool columns) const
    {
        const float tol = cfg.contact;
        // a vertical move from y0 to y1 (either way), the body free at every height on the way: sampled every half
        // yard and at both ends, which no face can slip between, since a face's interval is at least the body's
        // height long
        auto column = [&](float x, float zc, const std::vector<CnHit>& hits, float y0, float y1) -> bool
        {
            const float lo = std::min(y0, y1), hi = std::max(y0, y1);
            for (float y = lo; y < hi; y += 0.5f)
                if (!freeAt(x, zc, hits, y))
                    return false;
            return freeAt(x, zc, hits, hi);
        };
        // over the cells crossed between the two (a crossing of more than one cell), the body free at z
        if (mid)
            for (const CnMid& m : *mid)
                if (!freeAt(m.x, m.z, *m.hits, z))
                    return false;
        // the horizontal sweep at z, as move's, against the faces of both cells and of the cells between
        const float dx = nx - cx, dz = nz - cz;
        const float dl = std::sqrt(dx * dx + dz * dz);
        const float dir[2] = { dx / dl, dz / dl };
        const float r = cfg.radius - cfg.contact;
        auto sweepBlocks = [&](const CnHit* startHit, int tri) -> bool
        {
            const CnTri& t = tris[tri];
            if (!(t.n[0] * dir[0] + t.n[2] * dir[1] < -1e-5f))
                return false;
            if (startHit && startHit->lo + tol < z && z < startHit->hi - tol)
                return false;  // already overlapping at the start
            float lo, hi, s;
            if (!footprint(t, cx, cz, nx, nz, r, lo, hi, s))
                return false;
            return lo + tol < z && z < hi - tol;
        };
        for (const CnHit& h : hc)
            if (sweepBlocks(&h, h.tri))
                return false;
        auto seen = [&](int tri, const std::vector<CnHit>* upto) -> bool
        {
            for (const CnHit& g : hc)
                if (g.tri == tri)
                    return true;
            if (mid)
                for (const CnMid& m : *mid)
                {
                    if (m.hits == upto)
                        break;
                    for (const CnHit& g : *m.hits)
                        if (g.tri == tri)
                            return true;
                }
            return false;
        };
        if (mid)
            for (const CnMid& m : *mid)
                for (const CnHit& h : *m.hits)
                    if (!seen(h.tri, m.hits) && sweepBlocks(nullptr, h.tri))
                        return false;
        for (const CnHit& h : hn)
            if (!seen(h.tri, nullptr) && sweepBlocks(nullptr, h.tri))
                return false;
        return !columns || (column(cx, cz, hc, a.t + cfg.lift, z) && column(nx, nz, hn, b.t + cfg.lift, z));
    }


    void CnGrid::build(const CnWorld& world, int cells, float originX, float originZ, float cellSize, CnStats& st)
    {
        w = cells;
        ox = originX;
        oz = originZ;
        cs = cellSize;
        // the world's lattice (GRID_SIZE / 2000 yd a cell) when the cell size is its float value
        csd = 0;
        if (std::fabs(cellSize - 533.33333333333 / 2000.0) < 1e-6)
        {
            csd = 533.33333333333 / 2000.0;
            ix0 = std::llround(originX / csd);
            iz0 = std::llround(originZ / csd);
        }
        start.assign((size_t)w * w + 1, 0);
        levels.clear();
        oneway.clear();
        std::vector<std::vector<CnHit>> prevHits(w), curHits(w);
        std::vector<CnLevel> tmp;
        struct Pair { float d; int a, b; };
        std::vector<Pair> pairs;

        auto link = [&](int cellA, float axp, float azp, const std::vector<CnHit>& ha,
                        int cellB, float bxp, float bzp, const std::vector<CnHit>& hb, int dirAB)
        {
            const uint32_t sa = start[cellA], na = start[cellA + 1] - sa;
            const uint32_t sb = start[cellB], nb = start[cellB + 1] - sb;
            if (!na || !nb)
                return;
            pairs.clear();
            const bool fast = world.allTerrain(ha) && world.allTerrain(hb);
            for (uint32_t i = 0; i < na; ++i)
                for (uint32_t j = 0; j < nb; ++j)
                {
                    const CnLevel& A = levels[sa + i];
                    const CnLevel& B = levels[sb + j];
                    if (std::fabs(A.s - B.s) > world.stepLimit(A, B))
                        continue;
                    bool ok;
                    if (fast)
                    {
                        ok = true;
                        ++st.fastLinks;
                    }
                    else
                    {
                        st.sweeps += 2;
                        const bool f = world.move(axp, azp, ha, A, bxp, bzp, hb, B);
                        const bool g = world.move(bxp, bzp, hb, B, axp, azp, ha, A);
                        ok = f && g;
                        if (f != g)
                        {
                            ++st.oneWay;
                            oneway.push_back({ sa + i, sb + j, (uint8_t)f, (uint8_t)g });
                        }
                    }
                    if (ok)
                        pairs.push_back({ std::fabs(A.t - B.t), (int)i, (int)j });
                }
            std::sort(pairs.begin(), pairs.end(), [](const Pair& x, const Pair& y)
            {
                if (x.d != y.d) return x.d < y.d;
                if (x.a != y.a) return x.a < y.a;
                return x.b < y.b;
            });
            const int dirBA = (dirAB + 2) & 3;
            for (const Pair& p : pairs)
            {
                CnLevel& A = levels[sa + p.a];
                CnLevel& B = levels[sb + p.b];
                if (A.con[dirAB] != 0xff || B.con[dirBA] != 0xff)
                    continue;
                if (p.a > 62 || p.b > 62)
                    continue;
                A.con[dirAB] = (uint8_t)p.b;
                B.con[dirBA] = (uint8_t)p.a;
                ++st.links;
            }
        };

        for (int j = 0; j < w; ++j)
        {
            const float z = cz(j);
            double t0 = nowSec();
            for (int i = 0; i < w; ++i)
            {
                const float x = cx(i);
                world.hitsAt(x, z, curHits[i]);
                st.hitTests += (long)curHits[i].size();
                world.levelsAt(x, z, curHits[i], tmp);
                const int cell = i + j * w;
                start[cell] = (uint32_t)levels.size();
                for (int k = (int)tmp.size() - 1; k >= 0; --k)
                    levels.push_back(tmp[k]);
                start[cell + 1] = (uint32_t)levels.size();
                ++st.cells;
            }
            double t1 = nowSec();
            st.secLevels += t1 - t0;
            for (int i = 0; i < w; ++i)
            {
                const float x = cx(i);
                const int cell = i + j * w;
                if (i > 0)  // with the cell at -x: from there +x is Recast direction 2
                    link(cell - 1, x - cs, z, curHits[i - 1], cell, x, z, curHits[i], 2);
                if (j > 0)  // with the cell at -z: from there +z is Recast direction 1
                    link(cell - w, x, z - cs, prevHits[i], cell, x, z, curHits[i], 1);
            }
            st.secLinks += nowSec() - t1;
            std::swap(prevHits, curHits);
        }
        st.levels = (long)levels.size();
    }

    void CnGrid::swimLinks(const CnWorld& world, const std::vector<uint32_t>& lstart, const std::vector<float>& ltop,
                           float swimDepth, std::vector<CnSwim>& out, CnStats& st) const
    {
        const double t0 = nowSec();
        const float tol = world.cfg.contact;
        static const int DX[4] = { -1, 0, 1, 0 }, DZ[4] = { 0, 1, 0, -1 };
        // per level: the water surface over it when it lies in deep water, else NAN
        std::vector<float> surface(levels.size(), NAN);
        for (int c = 0; c < w * w; ++c)
            for (uint32_t k = start[c]; k < start[c + 1]; ++k)
                for (uint32_t q = lstart[c]; q < lstart[c + 1]; ++q)
                    if (ltop[q] > levels[k].t)
                    {
                        if (ltop[q] - levels[k].t > swimDepth)
                            surface[k] = ltop[q];
                        break;
                    }
        // the hits of the rows within SWIM_GAP of the current one, computed when first needed
        const int ringN = 2 * SWIM_GAP + 1;
        std::vector<int> ringRow(ringN, -1);
        std::vector<std::vector<std::vector<CnHit>>> ringHits(ringN, std::vector<std::vector<CnHit>>(w));
        std::vector<std::vector<uint8_t>> ringHave(ringN, std::vector<uint8_t>(w, 0));
        auto hitsOf = [&](int i, int j) -> const std::vector<CnHit>&
        {
            const int r = j % ringN;
            if (ringRow[r] != j)
            {
                ringRow[r] = j;
                std::fill(ringHave[r].begin(), ringHave[r].end(), 0);
            }
            if (!ringHave[r][i])
            {
                ringHave[r][i] = 1;
                world.hitsAt(cx(i), cz(j), ringHits[r][i]);
            }
            return ringHits[r][i];
        };
        // per level, its column: the body rising from it is free at every half-yard sample up to freeTo, and the first
        // sample found blocked is blockedAt (+inf while none); extended as the moves need it
        std::vector<float> freeTo(levels.size(), -1e30f), blockedAt(levels.size(), 1e30f);
        // the rise from level k of cell (i, j) to y: every sample below y and y itself free (as swimMove's column)
        auto columnOk = [&](uint32_t k, int ci, int cj, const std::vector<CnHit>& hits, float y) -> bool
        {
            const float base = levels[k].t + world.cfg.lift;
            if (y < base)
                return true;
            if (y >= blockedAt[k])
                return false;
            if (freeTo[k] < base)
                freeTo[k] = base - 0.5f;
            const float x = cx(ci), z = cz(cj);
            while (freeTo[k] + 0.5f < y)
            {
                const float s = freeTo[k] + 0.5f;
                if (!world.freeAt(x, z, hits, s))
                {
                    blockedAt[k] = s;
                    return false;
                }
                freeTo[k] = s;
            }
            return world.freeAt(x, z, hits, y);
        };
        std::unordered_set<uint64_t> done;  // the level pairs linked so far (lower level index first)
        std::vector<CnMid> mid;
        std::vector<float> zs;
        CnLevel water{};  // the water surface as a level the swimmer steps from: terrain
        water.terrain = 1;
        for (int j = 0; j < w; ++j)
            for (int i = 0; i < w; ++i)
            {
                const int c = i + j * w;
                for (uint32_t ka = start[c]; ka < start[c + 1]; ++ka)
                {
                    const float sA = surface[ka];
                    if (std::isnan(sA) || ka - start[c] > 254)
                        continue;
                    const CnLevel& A = levels[ka];
                    for (int d = 0; d < 4; ++d)
                    {
                        // the walk link in this direction carries the swimmer on: no crossing of more than one cell
                        bool linked = A.con[d] != 0xff;
                        for (int K = 1; K <= SWIM_GAP; ++K)
                        {
                            if (K > 1 && linked)
                                break;
                            const int ni = i + DX[d] * K, nj = j + DZ[d] * K;
                            if (ni < 0 || nj < 0 || ni >= w || nj >= w)
                                break;
                            const int n = ni + nj * w;
                            if (start[n] == start[n + 1])
                                continue;
                            bool any = false;
                            for (uint32_t kb = start[n]; kb < start[n + 1]; ++kb)
                            {
                                if (K == 1 && A.con[d] == (uint8_t)(kb - start[n]))
                                    continue;  // walk-linked
                                if (kb - start[n] > 254)
                                    continue;
                                const uint64_t key = (uint64_t)std::min(ka, kb) << 32 | std::max(ka, kb);
                                if (done.count(key))
                                {
                                    any = true;
                                    continue;
                                }
                                const CnLevel& B = levels[kb];
                                const float sB = surface[kb];
                                const bool deepB = !std::isnan(sB);
                                // the feet heights the swimmer may cross at
                                const float zlo = std::max(A.t, B.t) + world.cfg.lift;
                                const float zhi = deepB ? std::min(sA, sB) : sA + world.stepLimit(water, B);
                                if (!(zlo <= zhi))
                                    continue;
                                ++st.swimTried;
                                const std::vector<CnHit>& hc = hitsOf(i, j);
                                const std::vector<CnHit>& hn = hitsOf(ni, nj);
                                mid.clear();
                                for (int k = 1; k < K; ++k)
                                    mid.push_back({ cx(i + DX[d] * k), cz(j + DZ[d] * k), &hitsOf(i + DX[d] * k, j + DZ[d] * k) });
                                const float ax = cx(i), az = cz(j), bx = cx(ni), bz = cz(nj);
                                // the heights to try: the lowest, just below and just above every face, the highest
                                zs.clear();
                                zs.push_back(zlo);
                                auto addFaces = [&](const std::vector<CnHit>& hl) {
                                    for (const CnHit& h : hl)
                                        for (float y : { h.lo + tol - 0.01f, h.hi - tol + 0.01f })
                                            if (y > zlo && y < zhi)
                                                zs.push_back(y);
                                };
                                addFaces(hc);
                                addFaces(hn);
                                for (const CnMid& m : mid)
                                    addFaces(*m.hits);
                                zs.push_back(zhi);
                                std::sort(zs.begin(), zs.end());
                                std::vector<CnMid> rmid(mid.rbegin(), mid.rend());
                                bool f = false, g = false;
                                for (float z : zs)
                                {
                                    // the two columns first (memoized): a height either column does not reach ends the
                                    // tries, since every higher one is blocked as well
                                    if (!columnOk(ka, i, j, hc, z) || !columnOk(kb, ni, nj, hn, z))
                                    {
                                        if (z >= blockedAt[ka] || z >= blockedAt[kb])
                                            break;
                                        continue;
                                    }
                                    if (!f && world.swimMove(ax, az, hc, A, bx, bz, hn, B, z, K > 1 ? &mid : nullptr, false))
                                        f = true;
                                    if (!g && world.swimMove(bx, bz, hn, B, ax, az, hc, A, z, K > 1 ? &rmid : nullptr, false))
                                        g = true;
                                    if (f && g)
                                        break;
                                }
                                if (!(f && g))
                                    continue;
                                done.insert(key);
                                any = true;
                                const uint8_t la = (uint8_t)(ka - start[c]), lb = (uint8_t)(kb - start[n]);
                                out.push_back({ (int32_t)c, la, (uint8_t)d, lb, (uint8_t)K });
                                out.push_back({ (int32_t)n, lb, (uint8_t)((d + 2) & 3), la, (uint8_t)K });
                                ++st.swimLinks;
                                if (!deepB)
                                    ++st.swimExits;
                                if (K > 1)
                                    ++st.swimGaps;
                            }
                            if (any)
                                linked = true;
                        }
                    }
                }
            }
        st.secSwim += nowSec() - t0;
    }

    int CnGrid::areas(std::vector<int>& area) const
    {
        const size_t n = levels.size();
        std::vector<int> par(n);
        for (size_t k = 0; k < n; ++k)
            par[k] = (int)k;
        auto find = [&](int a)
        {
            while (par[a] != a)
            {
                par[a] = par[par[a]];
                a = par[a];
            }
            return a;
        };
        // every link is stored at both ends, so the directions +x (2) and +z (1) see each link once
        for (int j = 0; j < w; ++j)
            for (int i = 0; i < w; ++i)
            {
                const int c = i + j * w;
                for (uint32_t k = start[c]; k < start[c + 1]; ++k)
                {
                    const CnLevel& L = levels[k];
                    if (L.con[2] != 0xff && i + 1 < w)
                    {
                        const int a = find((int)k), b = find((int)(start[c + 1] + L.con[2]));
                        if (a != b)
                            par[std::max(a, b)] = std::min(a, b);
                    }
                    if (L.con[1] != 0xff && j + 1 < w)
                    {
                        const int a = find((int)k), b = find((int)(start[c + w] + L.con[1]));
                        if (a != b)
                            par[std::max(a, b)] = std::min(a, b);
                    }
                }
            }
        // the root of every set is its first level, so numbering the roots in level order is deterministic
        area.assign(n, -1);
        int count = 0;
        for (size_t k = 0; k < n; ++k)
        {
            const int r = find((int)k);
            if (r == (int)k)
                area[k] = count++;
            else
                area[k] = area[r];
        }
        return count;
    }

    void CnGrid::cells(std::vector<uint32_t>& cellOf) const
    {
        cellOf.assign(levels.size(), 0);
        for (int c = 0; c < w * w; ++c)
            for (uint32_t k = start[c]; k < start[c + 1]; ++k)
                cellOf[k] = (uint32_t)c;
    }

    void CnGrid::dropLevels(const std::vector<uint8_t>& drop)
    {
        std::vector<uint32_t> newIdx(levels.size(), UINT32_MAX);
        std::vector<uint8_t> newSlot(levels.size(), 0xff);
        std::vector<uint32_t> ns(start.size(), 0);
        uint32_t m = 0;
        for (int c = 0; c < w * w; ++c)
        {
            ns[c] = m;
            uint8_t slot = 0;
            for (uint32_t k = start[c]; k < start[c + 1]; ++k)
                if (!drop[k])
                {
                    newIdx[k] = m++;
                    newSlot[k] = slot++;
                }
        }
        ns[w * w] = m;
        static const int DX[4] = { -1, 0, 1, 0 }, DZ[4] = { 0, 1, 0, -1 };
        std::vector<CnLevel> out;
        out.reserve(m);
        for (int c = 0; c < w * w; ++c)
        {
            const int i = c % w, j = c / w;
            for (uint32_t k = start[c]; k < start[c + 1]; ++k)
            {
                if (drop[k])
                    continue;
                CnLevel L = levels[k];
                for (int d = 0; d < 4; ++d)
                {
                    if (L.con[d] == 0xff)
                        continue;
                    const uint32_t mk = start[(i + DX[d]) + (j + DZ[d]) * w] + L.con[d];
                    L.con[d] = drop[mk] ? 0xff : newSlot[mk];
                }
                out.push_back(L);
            }
        }
        std::vector<OneWay> ow;
        for (const OneWay& o : oneway)
            if (!drop[o.a] && !drop[o.b])
                ow.push_back({ newIdx[o.a], newIdx[o.b], o.f, o.g });
        levels.swap(out);
        start.swap(ns);
        oneway.swap(ow);
    }
}
