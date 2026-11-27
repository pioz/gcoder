#ifndef GCODER_CLI_H
#define GCODER_CLI_H

#include "job.h"

#include <stdio.h>

/* Shows the job in a window, or saves a screenshot of it at screenshot_time seconds when
   screenshot_path is not NULL. Returns an exit code. */
typedef int (*ViewerFn)(const Job *job, const char *screenshot_path, double screenshot_time);

/* gcoder <conf.yml> [--view] [--screenshot <png> --at <seconds>] | inspect <file> | -h, --help (in any position).
   Writes the summary to out and failures to errout; returns the process exit code. */
int cli_main(int argc, char **argv, FILE *out, FILE *errout, ViewerFn viewer);

#endif
