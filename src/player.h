#ifndef GCODER_PLAYER_H
#define GCODER_PLAYER_H

#include "gcode.h"
#include "simulate.h"

#include <stddef.h>

/* Playback of parsed gcode on a heightmap: the material left at any time t, reachable by seeking in
   either direction. Segment i runs from the previous segment's t_end (0 for the first) to its own
   t_end. The committed state always sits on a segment boundary; the segment under the playhead is
   applied with its fraction on a scratch copy. Full heightmap snapshots are kept every interval
   segments (and at t = 0), so seeking backwards restores the latest snapshot at or before the target
   and replays from there; seeking forwards replays from the current state. No rendering here. */

#define PLAYER_SNAPSHOT_SEGMENTS 500                     /* default snapshot interval */
#define PLAYER_SNAPSHOT_BUDGET ((size_t)512 << 20)      /* bytes of snapshots at most */

typedef struct Player Player;

/* stock and segs must outlive the player (stock is the t = 0 snapshot; it is never modified).
   The interval is PLAYER_SNAPSHOT_SEGMENTS, widened until the snapshots fit PLAYER_SNAPSHOT_BUDGET. */
Player *player_new(const HeightMap *stock, const SegmentList *segs, double tool_radius, double stock_bottom);
/* As player_new with an explicit interval (>= 1) and snapshot budget: the interval is widened until
   all snapshots after t = 0 fit in budget_bytes (none fit: only the t = 0 one is used). */
Player *player_new_with(const HeightMap *stock, const SegmentList *segs, double tool_radius,
                        double stock_bottom, int interval, size_t budget_bytes);
int player_snapshot_interval(const Player *p);          /* the interval in use */

void player_seek(Player *p, double t);                  /* any direction; clamps to [0, duration] */
double player_time(const Player *p);
double player_duration(const Player *p);
const HeightMap *player_surface(const Player *p);       /* state at player_time */
void player_tool(const Player *p, double xyz[3]);       /* tool tip; (0, 0, 0) without segments */
int player_segment(const Player *p);                    /* index of the segment under the playhead; -1 without segments */
/* Cells changed since the last call (inclusive indices), then resets. Empty: *ix0 > *ix1 and *iy0 > *iy1.
   The first call after player_new returns the whole grid. */
void player_dirty_rect(Player *p, int *ix0, int *iy0, int *ix1, int *iy1);
void player_free(Player *p);

#endif
