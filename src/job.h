#ifndef GCODER_JOB_H
#define GCODER_JOB_H

#include "config.h"
#include "cut_features.h"
#include "gcode.h"
#include "layers.h"
#include "models.h"
#include "simulate.h"
#include "toolpath.h"

typedef struct {
    Config cfg; Models models; Layers layers; FeatureList features;
    Toolpath toolpath; StrBuf gcode; SegmentList segments;
    HeightMap stock_h, target_h, result_h;
    IssueList issues;             /* model issues, then toolpath issues (for a 3D stock, the thin differences
                                     collapsed into one after them), then verification issues */
} Job;

/* Config -> models -> layers -> heightmaps (the target map checked against the target bodies'
   footprint) -> features -> toolpath -> gcode -> parse -> simulate and verify.
   Returns false only for failures before moves exist (*err says why); the job is then released,
   except that cfg stays filled in once the config loaded, and issues keeps the warnings gathered
   before the failure (release them with job_free). With no features (target matches stock)
   it returns true with features.count == 0 and no gcode. Nothing is written to disk. */
bool job_run(const char *config_path, Job *job, Error *err);
bool job_rejected(const Job *job);                                /* any SEV_ERROR issue */
double job_duration(const Job *job);                              /* seconds */
void job_free(Job *job);

/* Most heightmap cells job_run will allocate per map. */
#define JOB_MAX_CELLS 48000000.0

#endif
