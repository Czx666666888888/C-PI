#ifndef CPI_COMPETITION_RECOVERY_H
#define CPI_COMPETITION_RECOVERY_H
/* One writer per budget. Task04 owns nav/goal, Task06 owns arm/safe.
 * The request id survives redispatch. Never reset a budget on a good frame. */
typedef struct {
    uint32_t request,code,since,last,done;
    uint8_t attempts;
} retry_t;
static volatile struct {
    retry_t nav,arm;
    uint32_t align_request,goal,at,good;
    uint8_t safe,moving,reissue,sent,skip_color;
    mission_error_t error;
    float x,y,yaw;
} recovery;
static inline uint8_t retry_start(volatile retry_t *r,uint32_t code,uint32_t now) {
    uint32_t id=g_mission.request.id;
    if(r->code) return 0;
    if(r->request!=id) {r->request=id;r->attempts=0;}
    if(r->attempts>=2U) return 0;
    r->attempts++;r->since=now;r->last=code;r->code=code;
    return 1;
}
static inline void retry_done(volatile retry_t *r,uint32_t now) {
    r->done=now;r->code=0;
}
static inline uint8_t arm_retry(uint32_t code,uint32_t now,uint32_t limit) {
    if(!recovery.arm.code) {
        recovery.good=0;recovery.sent=0;
        if(!retry_start(&recovery.arm,code,now)) return 0;
    }
    return recovery.arm.code==code && now-recovery.arm.since<limit;
}
static inline uint8_t recovery_oled(char rows[8][22],uint32_t now) {
    retry_t r;
    uint8_t arm;
    taskENTER_CRITICAL();
    arm=recovery.arm.code || (!recovery.nav.code && recovery.arm.last &&
        (!recovery.nav.last || (int32_t)(recovery.arm.done-recovery.nav.done)>0));
    r=arm?recovery.arm:recovery.nav;
    taskEXIT_CRITICAL();
    if(!r.code && (!r.last || now-r.done>=800U)) return 0;
    memset(rows,0,8U*22U);
    snprintf(rows[0],22,"RECOVERY %s",r.code?"PAUSE":"RESUME");
    snprintf(rows[1],22,"RAW:%08lX",(unsigned long)r.last);
    snprintf(rows[2],22,"TRY:%u/2  %s",(unsigned)r.attempts,arm?"ARM":"OPS");
    snprintf(rows[3],22,"%s",r.last==0x81044U?"ID6 STALL":
        r.last==0x81039U?"ID6 LIMIT":r.last==0x81013U?"ARM DRIFT":
        r.last==0x81023U?"GM HOLD":r.last==0x75003U?"SEARCH":
        r.last==0x74005U?"EXIT POINT":r.last==0x74008U?"HOLD DRIFT":
        r.last>=0x75011U && r.last<=0x75013U?"VIEW OFFSET":"ALIGN TIMEOUT");
    snprintf(rows[4],22,"%s",!r.code?"CONTINUE":arm?
        (recovery.skip_color?"WAIT NEXT COLOR":recovery.sent?"VERIFY":"WAIT FEEDBACK"):
        recovery.moving?"RETURN TO POINT":recovery.safe?"WAIT STOP ACK":"WAIT SAFE HEIGHT");
    snprintf(rows[5],22,"TIME:%lums",(unsigned long)((r.code?now:r.done)-r.since));
    snprintf(rows[6],22,"B:%u ITEM:%u",(unsigned)g_mission.batch+1U,(unsigned)g_mission.item+1U);
    snprintf(rows[7],22,"REQ:%lu",(unsigned long)r.request);
    return 1;
}
#endif
