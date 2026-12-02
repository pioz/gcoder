#ifndef GCODER_VIEWER_H
#define GCODER_VIEWER_H

#include "job.h"

/* The raylib window: plays the job's gcode back with material removal (see player.h). The job must
   have its height maps: job_run succeeded and found something to cut. Returns an
   exit code (1 when the window cannot be created). With screenshot_path not NULL it seeks to
   screenshot_time (clamped to the job), renders one frame with the UI, saves it as a PNG and returns
   without waiting for input; a screenshot at the end of the job shows the Compare colouring. */
int viewer_run(const Job *job, const char *screenshot_path, double screenshot_time);

#endif
