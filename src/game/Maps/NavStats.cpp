// Timing counters for the on-server measurement of the two navigation engines. Every series keeps its count, its sum,
// its largest value and a histogram in microseconds to three significant digits; an interval's histograms add up to
// any longer window exactly, so the percentiles of a whole run come from the lines of its intervals.

#include "NavStats.h"
#include "NavGridManager.h"
#include "PerfStats.h"
#include "World.h"

#include <algorithm>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <ctime>
#include <map>
#include <mutex>
#include <sys/resource.h>
#include <vector>

namespace NavStats
{
std::atomic<bool> g_enabled{ false };

namespace
{
struct Series
{
    uint64 n = 0;
    uint64 sumNs = 0;
    uint64 maxNs = 0;
    std::map<uint32, uint32> hist;
};

std::mutex g_lock;
std::map<std::string, Series> g_series;
FILE* g_file = nullptr;
uint32 g_intervalSeconds = 0;
std::chrono::steady_clock::time_point g_lastFlush;

uint32 g_slowTickMs = 0;

// the world thread's queries in the current world update (the slow tick log); on only in the world thread between
// WorldTickBegin and WorldTick
struct TickUnit
{
    uint32 guid;
    uint32 n;
    uint64 ns;
    uint64 maxNs;
};
struct TickCounters
{
    bool on = false;
    std::chrono::system_clock::time_point start;
    uint32 n[Q_MAX] = {};
    uint64 ns[Q_MAX] = {};
    uint64 maxNs[Q_MAX] = {};
    std::vector<TickUnit> units;  // path searches per unit
};
thread_local TickCounters t_tick;

char const* const g_queryNames[Q_MAX] = { "path.creature", "path.player", "path.reused", "walk.hit", "walk.random", "path.pet" };

uint32 Bucket(uint64 ns)
{
    uint64 const us = ns / 1000;
    if (us < 1000)
        return uint32(us);
    if (us < 10000)
        return uint32(us / 10 * 10);
    if (us < 100000)
        return uint32(us / 100 * 100);
    return uint32(std::min<uint64>(us / 1000 * 1000, 0xFFFFFFFFu));
}

// the caller holds g_lock
void Add(std::string const& name, uint64 ns)
{
    Series& s = g_series[name];
    ++s.n;
    s.sumNs += ns;
    if (ns > s.maxNs)
        s.maxNs = ns;
    ++s.hist[Bucket(ns)];
}

uint64 StatusKb(char const* key)
{
    FILE* f = fopen("/proc/self/status", "r");
    if (!f)
        return 0;
    char line[256];
    size_t const len = strlen(key);
    uint64 kb = 0;
    while (fgets(line, sizeof(line), f))
    {
        if (strncmp(line, key, len) == 0)
        {
            kb = strtoull(line + len, nullptr, 10);
            break;
        }
    }
    fclose(f);
    return kb;
}
}

void Configure(uint32 intervalSeconds, std::string const& logsDir, uint32 slowTickMs)
{
    std::lock_guard<std::mutex> guard(g_lock);
    g_intervalSeconds = intervalSeconds;
    g_slowTickMs = slowTickMs;
    if (intervalSeconds && !g_file)
        g_file = fopen((logsDir + "navstats.log").c_str(), "a");
    g_series.clear();
    g_lastFlush = std::chrono::steady_clock::now();
    g_enabled.store(intervalSeconds && g_file, std::memory_order_relaxed);
}

void MapTick(uint32 mapId, uint32 instanceId, uint64 workNs, uint64 waitNs)
{
    char name[64];
    snprintf(name, sizeof(name), "map.%u.%u", mapId, instanceId);
    std::string const base(name);
    std::lock_guard<std::mutex> guard(g_lock);
    Add(base + ".work", workNs);
    if (waitNs)
        Add(base + ".wait", waitNs);
}

void WorldTickBegin()
{
    TickCounters& t = t_tick;
    t.on = g_slowTickMs != 0;
    if (!t.on)
        return;
    t.start = std::chrono::system_clock::now();
    for (int q = 0; q < Q_MAX; ++q)
        t.n[q] = 0, t.ns[q] = 0, t.maxNs[q] = 0;
    t.units.clear();
}

void WorldTick(uint32 diffMs, uint64 updateNs, uint64 mapSystemNs, uint64 hooksNs)
{
    {
        std::lock_guard<std::mutex> guard(g_lock);
        Add("world.diff", uint64(diffMs) * 1000000);
        Add("world.update", updateNs);
        Add("world.maps", mapSystemNs);
        Add("world.hooks", hooksNs);
    }
    TickCounters& t = t_tick;
    if (!t.on)
        return;
    t.on = false;
    if (updateNs < uint64(g_slowTickMs) * 1000000 || !g_file)
        return;
    // W START_MS update maps hooks (us), per query kind n:us:max_us, the units with the most path search time
    // guid:n:us:max_us
    std::sort(t.units.begin(), t.units.end(), [](TickUnit const& a, TickUnit const& b) { return a.ns > b.ns; });
    char line[1024];
    int len = snprintf(line, sizeof(line), "W %lld update=%llu maps=%llu hooks=%llu",
        (long long)std::chrono::duration_cast<std::chrono::milliseconds>(t.start.time_since_epoch()).count(),
        (unsigned long long)(updateNs / 1000), (unsigned long long)(mapSystemNs / 1000), (unsigned long long)(hooksNs / 1000));
    for (int q = 0; q < Q_MAX && len < (int)sizeof(line); ++q)
        len += snprintf(line + len, sizeof(line) - len, " %s=%u:%llu:%llu", g_queryNames[q], t.n[q], (unsigned long long)(t.ns[q] / 1000),
            (unsigned long long)(t.maxNs[q] / 1000));
    if (len < (int)sizeof(line))
        len += snprintf(line + len, sizeof(line) - len, " units=%zu top=", t.units.size());
    for (size_t i = 0; i < t.units.size() && i < 5 && len < (int)sizeof(line); ++i)
        len += snprintf(line + len, sizeof(line) - len, "%s%u:%u:%llu:%llu", i ? "," : "", t.units[i].guid, t.units[i].n,
            (unsigned long long)(t.units[i].ns / 1000), (unsigned long long)(t.units[i].maxNs / 1000));
    std::lock_guard<std::mutex> guard(g_lock);
    fprintf(g_file, "%s\n", line);
}

void RecordQuery(Query query, uint64 ns, uint32 guid)
{
    TickCounters& t = t_tick;
    if (t.on)
    {
        ++t.n[query];
        t.ns[query] += ns;
        t.maxNs[query] = std::max(t.maxNs[query], ns);
        if (guid && (query == Q_PATH_PLAYER || query == Q_PATH_CREATURE || query == Q_PATH_PET))
        {
            auto it = std::find_if(t.units.begin(), t.units.end(), [guid](TickUnit const& u) { return u.guid == guid; });
            if (it == t.units.end())
                t.units.push_back({ guid, 1, ns, ns });
            else
            {
                ++it->n;
                it->ns += ns;
                it->maxNs = std::max(it->maxNs, ns);
            }
        }
    }
    std::lock_guard<std::mutex> guard(g_lock);
    Add(g_queryNames[query], ns);
}

void Flush()
{
    if (!Enabled())
        return;
    auto const now = std::chrono::steady_clock::now();
    if (now - g_lastFlush < std::chrono::seconds(g_intervalSeconds))
        return;
    g_lastFlush = now;

    std::map<std::string, Series> series;
    {
        std::lock_guard<std::mutex> guard(g_lock);
        series.swap(g_series);
    }

    long long const unixTime = (long long)time(nullptr);
    rusage usage;
    getrusage(RUSAGE_SELF, &usage);
    NavGridStats const& ng = sNavGridMgr.GetStats();
    fprintf(g_file, "T %lld uptime=%u rss_kb=%llu hwm_kb=%llu cpu_user_ms=%lld cpu_sys_ms=%lld sessions=%u players=%d creatures=%d engine=%u"
        " ng_queries=%llu ng_incomplete=%llu ng_unreachable=%llu ng_near=%llu ng_near_rejected=%llu ng_capped=%llu ng_repairs=%llu"
        " ng_decodes=%llu ng_lookups=%llu ng_ns=%llu ng_slowest_ns=%llu ng_local_repairs=%llu ng_work_limited=%llu ng_work=%llu ng_memo_hits=%llu\n",
        unixTime, sWorld.GetUptime(), (unsigned long long)StatusKb("VmRSS:"), (unsigned long long)StatusKb("VmHWM:"),
        (long long)usage.ru_utime.tv_sec * 1000 + usage.ru_utime.tv_usec / 1000,
        (long long)usage.ru_stime.tv_sec * 1000 + usage.ru_stime.tv_usec / 1000,
        sWorld.GetActiveSessionCount(), PerfStats::g_totalPlayers, PerfStats::g_totalCreatures, sNavGridMgr.IsActive() ? 1u : 0u,
        (unsigned long long)ng.queries.load(), (unsigned long long)ng.incomplete.load(), (unsigned long long)ng.unreachable.load(),
        (unsigned long long)ng.nearSpot.load(), (unsigned long long)ng.nearRejected.load(), (unsigned long long)ng.capped.load(),
        (unsigned long long)ng.repairs.load(), (unsigned long long)ng.decodes.load(), (unsigned long long)ng.lookups.load(),
        (unsigned long long)ng.nanoseconds.load(), (unsigned long long)ng.slowest.load(), (unsigned long long)ng.localRepairs.load(),
        (unsigned long long)ng.workLimited.load(), (unsigned long long)ng.work.load(), (unsigned long long)ng.memoHits.load());
    for (auto const& [name, s] : series)
    {
        fprintf(g_file, "S %lld %s n=%llu sum_ns=%llu max_ns=%llu h=", unixTime, name.c_str(),
            (unsigned long long)s.n, (unsigned long long)s.sumNs, (unsigned long long)s.maxNs);
        bool first = true;
        for (auto const& [bucket, count] : s.hist)
        {
            fprintf(g_file, first ? "%u:%u" : ",%u:%u", bucket, count);
            first = false;
        }
        fputc('\n', g_file);
    }
    fflush(g_file);
}
}
