/* Real scheduler transition, injected communication snapshots. */
#include "competition.h"
#include <assert.h>
#include <stdio.h>
#include <string.h>
#include "competition_comm.h"

int main(void) {
    comm_sample_t s={.pose=1,.ready=1,.online=1,.automatic=1,.batch=1};
    mission_t *m=&g_mission;
    mission_result_t done={.id=60,.received=1,.mechanical=1,.done=1};
    char rows[8][22];
    m->state=M_RUNNING;m->awaiting=1;m->batch=1;m->length=2;
    m->request=(mission_request_t){.kind=MC_TURN,.batch=1,.phase=P_C_PLACE,.id=60};
    m->program[1]=(mission_request_t){.kind=MC_NAV,.batch=1,.phase=P_C_PLACE};
    assert(comm_stage(m)==COMM_TURN);
    mission_accept(m,&done,1000);
    s.stage=comm_stage(m);assert(s.stage==COMM_HANDOFF);
    s.can++;assert(!comm_check(1001,&s));
    s.gm++;assert(comm_check(1002,&s)==COMM_GM);
    s.code=COMM_GM;comm_failure=s;
    assert(comm_oled(rows,COMM_GM) && strstr(rows[2],"B2 HANDOFF") &&
           strstr(rows[1],"GM6020") && strstr(rows[6],"G1"));
    m->program[1].kind=MC_ARM;assert(comm_stage(m)==COMM_OTHER);
    m->request.kind=MC_NAV;m->awaiting=1;s.stage=comm_stage(m);
    assert(s.stage==COMM_DRIVE && comm_check(1200,&s)==COMM_GM);
    assert(!comm_check(1201,&s));
    s.pi_rx++;assert(comm_check(1202,&s)==COMM_PI_RX);
    s.can++;assert(comm_check(1203,&s)==COMM_MULTI);
    s.pi_rx--;assert(comm_check(1203,&s)==COMM_CAN);
    s.stage=COMM_OTHER;assert(comm_check(1401,&s)==COMM_CAN);
    s.stage=COMM_HANDOFF;s.oneshot++;assert(comm_check(1402,&s)==COMM_COMMAND);
    s.bus_off++;assert(comm_check(1402,&s)==COMM_BUS_OFF);
    s=comm_base;s.stage=COMM_HANDOFF;
    s.ready=0;assert(comm_check(1500,&s)==COMM_CHASSIS);s.ready=1;
    s.pose=0;assert(comm_check(1500,&s)==COMM_POSE);
    s.jump=1;assert(comm_check(1500,&s)==COMM_JUMP);
    s.ops_rx++;assert(comm_check(1500,&s)==COMM_OPS_RX);
    s=comm_base;s.online=0;assert(comm_check(1500,&s)==COMM_HEARTBEAT);
    s.online=1;s.automatic=0;assert(comm_check(1500,&s)==COMM_MODE);
    s.automatic=1;s.late=50;assert(comm_check(1500,&s)==COMM_TASK06);
    s.late=49;assert(!comm_check(1500,&s));
    s.gm=comm_base.gm=65535U;s.gm=0;
    assert(!comm_check(UINT32_MAX-50U,&s));
    s.gm++;assert(comm_check(148,&s)==COMM_GM && !comm_check(149,&s));
    puts("PASS actual turn-to-drive handoff, shared 200ms budget, hard faults, frozen OLED and wrap");
    return 0;
}
