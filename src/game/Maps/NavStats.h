// Timing counters for the on-server measurement of the two navigation engines (Navigation.StatsInterval): the work
// time of every map update and world update, the time of every path search and walk query, the process's CPU time and
// memory, and the navigation grid's counters, written to navstats.log in the logs folder once per interval.

#ifndef MANGOS_NAVSTATS_H
#define MANGOS_NAVSTATS_H

#include "Platform/Define.h"

#include <atomic>
#include <chrono>
#include <string>

namespace NavStats
{
    enum Query
    {
        Q_PATH_CREATURE,   // PathInfo::calculate for a creature
        Q_PATH_PLAYER,     // PathInfo::calculate for a player (bots included)
        Q_PATH_REUSED,     // PathInfo::calculate that returned Detour's precalculated path (counted here instead)
        Q_WALK_HIT,        // Map::GetWalkHitPosition
        Q_WALK_RANDOM,     // Map::GetWalkRandomPosition
        Q_PATH_PET,        // PathInfo::calculate for a pet (counted here instead of Q_PATH_CREATURE)
        Q_MAX
    };

    extern std::atomic<bool> g_enabled;
    inline bool Enabled() { return g_enabled.load(std::memory_order_relaxed); }

    // interval 0 turns the counters off; slowTickMs (0: off) writes a "W" line for every world update of at least that
    // many ms with the queries the world thread made in it and the units whose path searches took the most time
    void Configure(uint32 intervalSeconds, std::string const& logsDir, uint32 slowTickMs = 0);
    void MapTick(uint32 mapId, uint32 instanceId, uint64 workNs, uint64 waitNs);
    // the world thread at the start of a world update (the slow tick log's per-tick counters start)
    void WorldTickBegin();
    void WorldTick(uint32 diffMs, uint64 updateNs, uint64 mapSystemNs, uint64 hooksNs);
    void RecordQuery(Query query, uint64 ns, uint32 guid = 0);
    // writes the interval's lines when the interval has passed; called by the world thread once per world update
    void Flush();

    // times its scope as one query of the given kind when the counters are on
    class QueryTimer
    {
        public:
            explicit QueryTimer(Query query, uint32 guid = 0) : m_query(query), m_guid(guid), m_on(Enabled())
            {
                if (m_on)
                    m_start = std::chrono::steady_clock::now();
            }
            ~QueryTimer()
            {
                if (m_on)
                    RecordQuery(m_query, uint64(std::chrono::duration_cast<std::chrono::nanoseconds>(std::chrono::steady_clock::now() - m_start).count()), m_guid);
            }
            void SetQuery(Query query) { m_query = query; }

        private:
            Query m_query;
            uint32 m_guid;
            bool m_on;
            std::chrono::steady_clock::time_point m_start;
    };
}

#endif
