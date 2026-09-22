// CLI-facing re-export of the rom0:/cdrom0:/... prefixed-string scanner.
// See src/common/recon_scan.h for ps2::scan_prefixed_strings /
// ps2::StringScan / ps2::StringHit / ps2::kDefaultStringPrefixes -- the
// implementation tests link against directly.
#pragma once
#include "common/recon_scan.h"
