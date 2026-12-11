/* Drive real StartTask06 with deterministic feedback, not a physical plant. */
static uint32_t route_ids[5], dwell_at[5], dwell_entries[5];
static uint32_t route_seen, previous_phase, previous_step, final_at, abort_at;
static uint32_t initial_id, abort_id, abort_step, abort_phase;
static uint32_t boot_tick, disturb_at;
static uint8_t injected, final_seen, abort_seen, disturbing;
static unsigned reverse_samples;
static const float route_angles[5]={CPI_GM6020_INITIAL_ANGLE_DEG,
 CPI_GM6020_PLACE1_ANGLE_DEG,CPI_GM6020_PLACE2_ANGLE_DEG,
 CPI_GM6020_PLACE3_ANGLE_DEG,CPI_GM6020_INITIAL_ANGLE_DEG};
static int is_case(const char *name) { return !strcmp(key_case,name); }
static void route_setup(int argc,char **argv) {
 key_case=argc>1?argv[1]:"route";
 if(is_case("tick_wrap"))tick=UINT32_MAX-1000U;
 if(is_case("id_wrap"))g_gm6020_test_command.request_id=UINT32_MAX-2U;
 initial_id=g_gm6020_test_command.request_id;boot_tick=tick;
 gimbal_PID_init();
 if(!is_case("wait_timeout") && !is_case("delayed"))
   valid(0,is_case("at_initial")?(unsigned)(route_angles[0]*8192.0f/360.0f+0.5f):1000U);
}
static void route_delay(unsigned ms) {
 uint32_t phase=g_gm6020_key_test_state,step=g_gm6020_key_test_step;
 uint32_t id=g_gm6020_key_test_request_id;
 unsigned raw;
 assert(step<5U);
 if(id && g_gm6020_test.ack_id==id && (!route_seen || route_ids[route_seen-1U]!=id)) {
   uint32_t expected=(route_seen?route_ids[route_seen-1U]:initial_id)+1U;
   if(!expected)expected=1U;
   assert(route_seen<5U && step==route_seen && id==expected);
   assert(g_gm6020_test.target_deg==route_angles[step]);
   assert(g_gm6020_test_command.command==(step==4U?3U:1U));
   if(step)assert(dwell_entries[step-1U] && (uint32_t)(tick-dwell_at[step-1U])>=3000U);
   route_ids[route_seen++]=id;
 }
 if(phase==5U && (previous_phase!=5U || previous_step!=step)) {
   dwell_at[step]=tick;dwell_entries[step]++;
 }
 if(phase==6U && !final_seen) { final_seen=1U;final_at=tick;assert(route_seen==5U && step==4U); }
 if(phase==3U || phase==4U || phase==7U) {
   if(!abort_seen) { abort_seen=1U;abort_at=tick;abort_id=id;abort_step=step;abort_phase=phase; }
   assert(id==abort_id && step==abort_step && phase==abort_phase);
   if(!is_case("manual_takeover"))assert(sent==0);
   if((uint32_t)(tick-abort_at)>=1000U) {
     if(is_case("wait_timeout"))assert(phase==3U && route_seen==0U);
     else if(is_case("stop_before") || is_case("arming_loss"))assert(phase==4U && route_seen==0U);
     else if(is_case("manual_takeover"))assert(phase==4U && route_seen==2U && g_gm6020_test.target_deg==45);
     else if(is_case("stop_dwell"))assert(phase==4U && route_seen==2U);
     else if(is_case("stop_final") || is_case("reverse_stop"))assert(phase==4U && route_seen==5U);
     else if(is_case("outside_pos24") || is_case("outside_neg24")) {
       assert(phase==7U && route_seen==1U && g_gm6020_test.state==GM6020_TEST_TIMEOUT);
     } else { assert(phase==7U && injected); }
     puts(key_case);longjmp(done,1);
   }
 }
 if(final_seen && (uint32_t)(tick-final_at)>=11000U && !abort_seen) {
   assert(route_seen==5U && id==route_ids[4] && g_gm6020_test_command.request_id==id);
   assert(g_gm6020_test.state==GM6020_TEST_REACHED);
   if(is_case("disturb_dwell"))assert(injected && dwell_entries[2]==2U);
   if(is_case("disturb_final"))assert(injected);
   if(is_case("reverse_return"))assert(injected && reverse_samples==7U);
   assert(is_case("route") || is_case("reverse_return") || is_case("at_initial") || is_case("disturb_dwell") || is_case("disturb_final") ||
          is_case("delayed") || is_case("tick_wrap") || is_case("id_wrap") ||
          !strncmp(key_case,"tolerance_",10));
   puts(key_case);longjmp(done,1);
 }
 if(!injected && !abort_seen) {
   if((is_case("gap_move") && step==1U && phase==2U) ||
      (is_case("gap_dwell") && step==2U && phase==5U) ||
      (is_case("gap_final") && phase==6U) ||
      (is_case("reverse_gap") && step==4U && phase==2U && g_gm6020_test.ack_id==id && g_gm6020_test.ack_id==id)) {
     tick+=100U;injected=1U; /* Resume frames before the next poll: epoch must catch it. */
   } else if((is_case("stop_before") && cycle==10U) ||
             (is_case("stop_dwell") && step==1U && phase==5U && (uint32_t)(tick-dwell_at[1])>=2990U) ||
             (is_case("stop_final") && phase==6U) ||
             (is_case("reverse_stop") && step==4U && phase==2U && g_gm6020_test.ack_id==id && g_gm6020_test.ack_id==id)) {
     assert(gimbal_test_stop());injected=1U;
   } else if(is_case("manual_takeover") && step==1U && phase==5U) {
     assert(gimbal_test_move_to(45,10000));injected=1U;
   } else if((is_case("disturb_dwell") && step==2U && phase==5U && (uint32_t)(tick-dwell_at[2])>=1000U) ||
             ((is_case("disturb_final") || is_case("reverse_return")) && phase==6U)) {
     disturbing=1U;disturb_at=tick;injected=1U;
   } else if((is_case("timeout_move") && step==1U && phase==2U) ||
             (is_case("timeout_final") && phase==6U))injected=1U;
 }
 previous_phase=phase;previous_step=step;
 assert(++cycle<4000U);tick+=ms;
 if((is_case("wait_timeout") && (uint32_t)(tick-boot_tick)<5200U) ||
    (is_case("delayed") && (uint32_t)(tick-boot_tick)<1000U) ||
    (is_case("arming_loss") && cycle>=5U && cycle<20U))return;
 raw=g_gm6020_test_command.request_id==initial_id?
     (is_case("at_initial")?(unsigned)(route_angles[0]*8192.0f/360.0f+0.5f):1000U):
     (unsigned)(g_gm6020_test_command.angle_deg*8192.0f/360.0f+0.5f);
 if(raw>=8192U)raw-=8192U;
 if(!strncmp(key_case,"reverse_",8) && step==4U) {
   static const float path[7]={30,0,330,270,225,212,210};
   if(g_gm6020_test.ack_id!=id)raw=1365U; /* Leave final request at 60deg until consumed. */
   else if(reverse_samples<7U) {
     assert(gimbal_yaw_speed_pid.ref<0); /* Real controller must choose the long negative path. */
     raw=(unsigned)(path[reverse_samples++]*8192.0f/360.0f+0.5f);
   }
   if(disturbing && g_gm6020_test.feedback_deg<200.0f)
     assert(gimbal_yaw_speed_pid.ref>0); /* Final hold correction uses shortest path. */
 }
 /* Persistent residual error at every pose, including the 0deg wrap. */
 if(!strncmp(key_case,"tolerance_",10) || !strncmp(key_case,"outside_",8)) {
   unsigned offset=strstr(key_case,"16")?16U:(strstr(key_case,"22")?22U:24U);
   raw=(raw+8192U+(strstr(key_case,"neg")?-((int)offset):(int)offset))%8192U;
   if(phase==5U || phase==6U) {
     /* Arrival must NOT disable position correction outside the 15-count dead zone. */
     assert(strstr(key_case,"neg")?sent>0:sent<0);
   }
 }
 if(disturbing && (uint32_t)(tick-disturb_at)<30U)
   raw=(raw+(is_case("reverse_return")?8192U-500U:100U))%8192U;
 if(injected && !abort_seen && (is_case("timeout_move") || is_case("timeout_final")))raw=(raw+200U)%8192U;
 valid(0,raw);
}
