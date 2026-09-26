// modload helpers the loadfile RPC server (iop_services.cpp) shares with the
// modload exports (iop_modload.cpp). Semantics follow ps2sdk
// iop/system/modload (SDK 3.1-era modload 2.9): see iop_modload.cpp.
#pragma once
#include <string>

#include "iop/hle/iop_hle.h"

namespace ps2::iop::hle::modl {

/// StopModule(id, args) as the loadfile server thread calls it (argv[0] =
/// "other"). Returns 0 when the module's stop entry is running - the reply
/// then comes through rpc_module_done(token, StopModule's return, the
/// entry's result) - or a KE_* error to reply with at once.
s32 stop_module_rpc(IopHle& h, s32 id, const std::string& args, u32 token, Site site);
/// UnloadModule(id): the module id, or KE_UNKNOWN_MODULE / KE_NOT_REMOVABLE
/// / KE_NOT_STOPPED.
s32 unload_module(IopHle& h, s32 id);
/// SearchModuleByName: the highest id of a registered module of that name.
s32 search_by_name(const IopHle& h, const std::string& name);
/// SearchModuleByAddress: the registered LLE module whose memory holds addr.
s32 search_by_address(const IopHle& h, u32 addr);

}  // namespace ps2::iop::hle::modl
