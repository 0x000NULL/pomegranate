#include "ui/samples.h"

#include "ui/layout.h"
#include "ui/painter.h"
#include "ui/screens/system.h"

namespace ps2::ui {

const std::vector<std::string_view>& sample_screens() {
    static const std::vector<std::string_view> names = {"system"};
    return names;
}

bool render_sample(std::string_view name, int w, int h, float scale, Canvas& out) {
    const ScreenFrame f = screen_frame(w, h, scale);
    out.resize(w, h);
    if (name == "system") {
        Painter p(out, f.scale, tok::kPaper);
        draw_system(p, f);
        return true;
    }
    return false;
}

}  // namespace ps2::ui
