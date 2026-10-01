// 00 System (docs/gui/mockups/00-system.png): the design language on one
// page - palettes, type roles, components. Not reachable from the app; it
// is the first golden and the reference sheet for the widgets.
#pragma once
#include "ui/layout.h"
#include "ui/painter.h"

namespace ps2::ui {

void draw_system(Painter& p, const ScreenFrame& f);

}  // namespace ps2::ui
