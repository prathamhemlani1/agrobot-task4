// correspond.cpp
#include "scan_matching_skeleton/correspond.h"
#include <cmath>
#include <limits>

using namespace std;

const int UP_SMALL   = 0;
const int UP_BIG     = 1;
const int DOWN_SMALL = 2;
const int DOWN_BIG   = 3;

// ---------------------------------------------------------------------------
// Naive O(n*m) correspondence — fixed index bug + proper second-best tracking
// ---------------------------------------------------------------------------
void getNaiveCorrespondence(vector<Point>& old_points,
                            vector<Point>& trans_points,
                            vector<Point>& points,
                            vector<vector<int>>& jump_table,
                            vector<Correspondence>& c,
                            float prob)
{
    c.clear();
    const int n = trans_points.size();
    const int m = old_points.size();

    for (int i = 0; i < n; ++i) {
        float min_dist        = numeric_limits<float>::max();
        float second_min_dist = numeric_limits<float>::max();
        int   min_index       = 0;
        int   second_index    = 0;

        for (int j = 0; j < m; ++j) {
            // FIX: was old_points[i].distToPoint2(&trans_points[j]) — wrong outer index
            float dist = old_points[j].distToPoint2(&trans_points[i]);

            if (dist < min_dist) {
                second_min_dist = min_dist;
                second_index    = min_index;
                min_dist        = dist;
                min_index       = j;
            } else if (dist < second_min_dist) {
                second_min_dist = dist;
                second_index    = j;
            }
        }

        c.push_back(Correspondence(
            &trans_points[i],
            &points[i],
            &old_points[min_index],
            &old_points[second_index]
        ));
    }
}

// ---------------------------------------------------------------------------
// Jump-table accelerated correspondence (replaces empty skeleton)
// Uses precomputed jump table to avoid scanning all m points for each query
// ---------------------------------------------------------------------------
void getCorrespondence(vector<Point>& old_points,
                       vector<Point>& trans_points,
                       vector<Point>& points,
                       vector<vector<int>>& jump_table,
                       vector<Correspondence>& c,
                       float prob)
{
    c.clear();
    const int n = trans_points.size();
    const int m = old_points.size();
    if (m == 0 || n == 0) return;

    int last_best = -1;

    for (int i = 0; i < n; ++i) {
        float query_r = trans_points[i].r;

        // Start search from last best or binary-search entry point
        int start = (last_best >= 0) ? last_best : 0;

        float min_dist     = numeric_limits<float>::max();
        float second_dist  = numeric_limits<float>::max();
        int   best         = start;
        int   second_best  = start;

        // Search upward (increasing index) using jump table
        int j = start;
        while (j >= 0 && j < m) {
            float dist = old_points[j].distToPoint2(&trans_points[i]);
            if (dist < min_dist) {
                second_dist = min_dist;
                second_best = best;
                min_dist    = dist;
                best        = j;
            } else if (dist < second_dist) {
                second_dist = dist;
                second_best = j;
            }

            // Use jump table to skip: if current old_point radius is already
            // farther than best found, we can jump
            if (old_points[j].r < query_r) {
                int next = jump_table[j][UP_BIG];
                if (next == m) break;          // no bigger-r point exists
                // Minimum possible distance from here: r difference alone
                if ((old_points[next].r - query_r) * (old_points[next].r - query_r)
                    >= min_dist) break;
                j = next;
            } else {
                int next = jump_table[j][UP_SMALL];
                if (next == m) break;
                if ((query_r - old_points[next].r) * (query_r - old_points[next].r)
                    >= min_dist) break;
                j = next;
            }
        }

        // Search downward from start
        j = start - 1;
        while (j >= 0) {
            float dist = old_points[j].distToPoint2(&trans_points[i]);
            if (dist < min_dist) {
                second_dist = min_dist;
                second_best = best;
                min_dist    = dist;
                best        = j;
            } else if (dist < second_dist) {
                second_dist = dist;
                second_best = j;
            }

            if (old_points[j].r < query_r) {
                int next = jump_table[j][DOWN_BIG];
                if (next < 0) break;
                if ((old_points[next].r - query_r) * (old_points[next].r - query_r)
                    >= min_dist) break;
                j = next;
            } else {
                int next = jump_table[j][DOWN_SMALL];
                if (next < 0) break;
                if ((query_r - old_points[next].r) * (query_r - old_points[next].r)
                    >= min_dist) break;
                j = next;
            }
        }

        last_best = best;
        c.push_back(Correspondence(
            &trans_points[i],
            &points[i],
            &old_points[best],
            &old_points[second_best]
        ));
    }
}

// ---------------------------------------------------------------------------
// Jump table builder — unchanged, this was correct in the original
// ---------------------------------------------------------------------------
void computeJump(vector<vector<int>>& table, vector<Point>& points)
{
    table.clear();
    const int n = points.size();

    for (int i = 0; i < n; ++i) {
        vector<int> v = {n, n, -1, -1};   // defaults: UP_* = n (sentinel), DOWN_* = -1

        for (int j = i + 1; j < n; ++j) {
            if (points[j].r < points[i].r) { v[UP_SMALL] = j; break; }
        }
        for (int j = i + 1; j < n; ++j) {
            if (points[j].r > points[i].r) { v[UP_BIG]   = j; break; }
        }
        for (int j = i - 1; j >= 0; --j) {
            if (points[j].r < points[i].r) { v[DOWN_SMALL] = j; break; }
        }
        for (int j = i - 1; j >= 0; --j) {
            if (points[j].r > points[i].r) { v[DOWN_BIG]   = j; break; }
        }

        table.push_back(v);
    }
}
