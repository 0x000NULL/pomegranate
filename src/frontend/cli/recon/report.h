// CLI-facing re-export of the recon report struct/writers/score. See
// src/common/recon_report.h for ps2::ReconReport / ps2::compute_score /
// ps2::write_text / ps2::write_json / ps2::manifest_row / ps2::manifest_header
// -- the implementation tests link against directly. cmd_info.cpp (not owned
// here) fills in a ReconReport from the disc/ELF and calls these.
#pragma once
#include "common/recon_report.h"
