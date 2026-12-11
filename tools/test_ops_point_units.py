"""Check that millimetre point settings produce the original metre goals."""
from pathlib import Path
import shutil
import subprocess

root = Path(__file__).resolve().parents[1]
out = root / '.local/ops-point-units'
out.mkdir(parents=True, exist_ok=True)
fixture = (root / 'tools/tests/vision_ops_host/harness.c').as_posix()
source = (root / 'firmware/Core/Src/ops_navigation.c').as_posix()
harness = out / 'points.c'
harness.write_text(f'''#define main vision_fixture_main
#include "{fixture}"
#undef main
#include "{source}"
static void expect_point(float x, float y) {{
    assert(fabsf(g_ops_goal.x_m-x)<1e-6f);
    assert(fabsf(g_ops_goal.y_m-y)<1e-6f);
    assert(g_ops_goal.command==1U);
    g_ops_nav.ack_id=g_ops_goal.request_id;
}}
int main(void) {{
    const unsigned steps[6]={{0,1,3,5,7,9}};
    const float xy[6][2]={{{{-1.05f,.05f}},{{-2.f,.05f}},{{-2.f,1.05f}},
                           {{-.2f,1.05f}},{{-.2f,1.9f}},{{-1.05f,1.9f}}}};
    assert(key_hold_x==0.f && fabsf(key_hold_y-.1f)<1e-6f);
    setup(50);
    for(unsigned j=0;j<6;j++) {{
        g_ops_route_step=steps[j];assert(route_submit());
        expect_point(xy[j][0],xy[j][1]);assert(g_ops_goal.hold_position==1U);
    }}
    ops_nav_QRcode();assert(fabsf(key_hold_x+1.05f)<1e-6f && fabsf(key_hold_y-.05f)<1e-6f);
    assert(ops_nav_Catch_1());expect_point(-2.f,.05f);
    assert(ops_nav_Catch_2());expect_point(-2.f,1.05f);
    g_ops_place_state=OPS_PLACE_ROTATE1;
    place_request_id=g_ops_nav.ack_id;g_ops_nav.state=OPS_NAV_REACHED;
    place_poll(1);assert(g_ops_place_state==OPS_PLACE_MOVE);expect_point(-.2f,1.05f);
    assert(ops_nav_stacking_1());expect_point(-.2f,1.9f);
    assert(ops_nav_stacking_2());expect_point(-1.05f,1.9f);
    assert(ops_nav_debug_y10cm());expect_point(0.f,.1f);
    puts("PASS: route and standalone millimetre settings preserve metre goals; hardware UNVERIFIED");
    return 0;
}}
''', encoding='utf-8')
exe = out / 'points.exe'
subprocess.run([shutil.which('gcc') or 'gcc', '-DCPI_PI_UART6_ENABLE=0', '-std=c99',
                '-Wall', '-Wextra', '-Werror', '-I', str(root / 'tools/tests/vision_ops_host'),
                '-I', str(root / 'firmware/Core/Inc'), str(harness),
                str(root / 'firmware/Core/Src/pi_link.c'), '-lm', '-o', str(exe)], check=True)
subprocess.run([str(exe)], check=True)
