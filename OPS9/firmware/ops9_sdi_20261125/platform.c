/*
 * 可调参数说明（仅注释；当前数值以正文定义和调用实参为准）
 * 定位方向/PPR/保护阈值统一读ops_config.h；本文件处理硬件，不另设轮径增益。
 * imu_set_baud(baud)实参为bit/s，启动115200且可自动扫描；USART2对C板固定115200 8N1，修改须同步C板USART1。
 * rx1[512]/rx2[128]/tx2[1024]为字节环形缓冲，索引回绕使用配套掩码，改容量必须同步所有索引运算。
 * IWDG分频6、重装625约4s(取决于LSI)，SysTick 1ms；时钟HSE成功72MHz、回退64MHz，baud按实际时钟计算。
 * STEP/DIR/INDEX引脚及反相后采样逻辑、定时器计数和中断优先级是电路约束，本次不调整。
 * OPS_DEBUG暂停冻结看门狗/参考定时器；暂停时转轮无法可靠测量方向，冻结不是计数校准。
 */
#include "platform.h"
#include "ops_config.h"
#include <string.h>

volatile uint32_t ops_ms;
uint32_t ops_clock_hz;
static volatile uint32_t counts[2],raw[2],idx_count[2],dir_edges[2];
static uint32_t hardware[2];
static volatile uint32_t faults,uart1_errors,uart2_errors,tx_drops;
static int32_t count_reference[2];
static uint16_t last_timer[2];
static uint8_t bad_samples[2];
static uint32_t rate_at,rate_old[2];
static volatile uint8_t rx1[512],rx2[128],tx2[1024];
static volatile uint16_t rh1,rt1,rh2,rt2,th2,tt2;
static void fault_or(uint32_t f)
{
    uint32_t key=__get_PRIMASK();__disable_irq();faults|=f;__set_PRIMASK(key);
}

static void pin_mode(GPIO_TypeDef *p,uint32_t n,uint32_t cfg)
{
    volatile uint32_t *r=n<8?&p->CRL:&p->CRH;uint32_t s=(n&7)*4;
    *r=(*r&~(15u<<s))|(cfg<<s);
}
static int wait_bit(volatile uint32_t *r,uint32_t mask,uint32_t value)
{
    uint32_t n=2000000;while((*r&mask)!=value && n)n--;return n!=0;
}
static void clock_init(void)
{
    RCC->CR|=RCC_CR_HSEON;
    FLASH->ACR=FLASH_ACR_PRFTBE|FLASH_ACR_LATENCY_2;
    if(wait_bit(&RCC->CR,RCC_CR_HSERDY,RCC_CR_HSERDY)){
        RCC->CFGR=RCC_CFGR_PLLSRC|RCC_CFGR_PLLMULL9|RCC_CFGR_PPRE1_DIV2;ops_clock_hz=72000000;
    }else{
        /* HSI/2 x16 =64 MHz. UART baud follows actual clock; status reports it. */
        RCC->CFGR=RCC_CFGR_PLLMULL16|RCC_CFGR_PPRE1_DIV2;ops_clock_hz=64000000;
    }
    RCC->CR|=RCC_CR_PLLON;
    if(!wait_bit(&RCC->CR,RCC_CR_PLLRDY,RCC_CR_PLLRDY))while(1){}
    RCC->CFGR=(RCC->CFGR&~RCC_CFGR_SW)|RCC_CFGR_SW_PLL;
    if(!wait_bit(&RCC->CFGR,RCC_CFGR_SWS,RCC_CFGR_SWS_PLL))while(1){}
    SystemCoreClock=ops_clock_hz;
}
static void timer_init(TIM_TypeDef *t)
{
    t->CR1=0;t->PSC=0;t->ARR=65535;t->CCMR1=1; /* CC1 maps to TI1, no input divider/filter. */
    t->CCER=TIM_CCER_CC1E;t->SMCR=TIM_SMCR_TS_2|TIM_SMCR_TS_0|TIM_SMCR_SMS;
    t->EGR=TIM_EGR_UG;t->SR=0;t->CNT=0;t->CR1=TIM_CR1_CEN;
}
void imu_set_baud(uint32_t baud)
{
    uint32_t key=__get_PRIMASK();__disable_irq();
    USART1->CR1=0;(void)USART1->SR;(void)USART1->DR;
    USART1->BRR=(ops_clock_hz+baud/2)/baud;rh1=rt1=0;
    USART1->CR1=USART_CR1_UE|USART_CR1_TE|USART_CR1_RE|USART_CR1_RXNEIE;
    __set_PRIMASK(key);
}
void platform_init(void)
{
#if OPS_DEBUG
    /* ST-Link halt: do not let IWDG reset the board while Watch is being set up.
       Freeze reference counters too. Motion while halted is not measurable. */
    DBGMCU->CR|=DBGMCU_CR_DBG_IWDG_STOP|DBGMCU_CR_DBG_TIM1_STOP|DBGMCU_CR_DBG_TIM2_STOP;
#endif
    clock_init();
    RCC->APB2ENR|=RCC_APB2ENR_AFIOEN|RCC_APB2ENR_IOPAEN|RCC_APB2ENR_IOPBEN|RCC_APB2ENR_IOPCEN|RCC_APB2ENR_USART1EN|RCC_APB2ENR_TIM1EN;
    RCC->APB1ENR|=RCC_APB1ENR_USART2EN|RCC_APB1ENR_TIM2EN;
    /* UART1 remapped to PB6/PB7; SWD remains available, JTAG released. */
    AFIO->MAPR=(AFIO->MAPR&~AFIO_MAPR_SWJ_CFG)|AFIO_MAPR_SWJ_CFG_JTAGDISABLE|AFIO_MAPR_USART1_REMAP;
    pin_mode(GPIOA,0,4);pin_mode(GPIOA,8,4);pin_mode(GPIOA,10,4);pin_mode(GPIOA,11,4);
    pin_mode(GPIOB,14,4);pin_mode(GPIOB,15,4);
    pin_mode(GPIOB,5,0); /* HWT101 zero pin high impedance. Software origin only. */
    pin_mode(GPIOA,4,0);pin_mode(GPIOA,5,0);pin_mode(GPIOB,0,0); /* Test outputs OFF at boot. */
    GPIOC->BSRR=1u<<13;pin_mode(GPIOC,13,2);
    GPIOB->BSRR=1u<<6;pin_mode(GPIOB,6,11);pin_mode(GPIOB,7,4);
    GPIOA->BSRR=1u<<2;pin_mode(GPIOA,2,11);pin_mode(GPIOA,3,4);
    USART2->BRR=(ops_clock_hz/2+57600)/115200;
    USART2->CR1=USART_CR1_UE|USART_CR1_TE|USART_CR1_RE|USART_CR1_RXNEIE;
    imu_set_baud(115200);
    timer_init(TIM1);timer_init(TIM2);
    /* EXTI0,8,10,11 use GPIOA; EXTI14,15 use GPIOB. */
    AFIO->EXTICR[0]&=~15u;AFIO->EXTICR[2]&=~(15u|15u<<8|15u<<12);
    AFIO->EXTICR[3]=(AFIO->EXTICR[3]&~(15u<<8|15u<<12))|(1u<<8)|(1u<<12);
    EXTI->PR=(1u<<0)|(1u<<8)|(1u<<10)|(1u<<11)|(1u<<14)|(1u<<15);
    EXTI->RTSR|=(1u<<0)|(1u<<8)|(1u<<10)|(1u<<11)|(1u<<14)|(1u<<15);
    EXTI->FTSR=(EXTI->FTSR&~((1u<<0)|(1u<<8)|(1u<<14)|(1u<<15)))|(1u<<10)|(1u<<11);
    EXTI->IMR|=(1u<<0)|(1u<<8)|(1u<<10)|(1u<<11)|(1u<<14)|(1u<<15);
    NVIC_SetPriorityGrouping(3);
    NVIC_SetPriority(EXTI0_IRQn,0);NVIC_EnableIRQ(EXTI0_IRQn);
    NVIC_SetPriority(EXTI9_5_IRQn,0);NVIC_EnableIRQ(EXTI9_5_IRQn);
    NVIC_SetPriority(EXTI15_10_IRQn,1);NVIC_EnableIRQ(EXTI15_10_IRQn);
    NVIC_SetPriority(USART1_IRQn,2);NVIC_EnableIRQ(USART1_IRQn);
    NVIC_SetPriority(USART2_IRQn,3);NVIC_EnableIRQ(USART2_IRQn);
    SysTick_Config(ops_clock_hz/1000);NVIC_SetPriority(SysTick_IRQn,4);
    /* ~4 s watchdog (nominal LSI). No motor/actuator outputs exist in this firmware. */
    IWDG->KR=0x5555;IWDG->PR=6;IWDG->RLR=625;IWDG->KR=0xaaaa;IWDG->KR=0xcccc;
}
void SysTick_Handler(void){ops_ms++;}
void EXTI0_IRQHandler(void)
{
    if(EXTI->PR&1u){EXTI->PR=1u;raw[1]++;counts[1]+=(GPIOA->IDR&(1u<<11))?(uint32_t)OPS_SIGN_Y:(uint32_t)(-OPS_SIGN_Y);}
}
void EXTI9_5_IRQHandler(void)
{
    if(EXTI->PR&(1u<<8)){EXTI->PR=1u<<8;raw[0]++;counts[0]+=(GPIOA->IDR&(1u<<10))?(uint32_t)OPS_SIGN_X:(uint32_t)(-OPS_SIGN_X);}
}
void EXTI15_10_IRQHandler(void)
{
    uint32_t pending=EXTI->PR&((1u<<10)|(1u<<11)|(1u<<14)|(1u<<15));EXTI->PR=pending;
    if(pending&(1u<<10))dir_edges[0]++;
    if(pending&(1u<<11))dir_edges[1]++;
    if(pending&(1u<<14))idx_count[0]++;
    if(pending&(1u<<15))idx_count[1]++;
}
void USART1_IRQHandler(void)
{
    uint32_t s=USART1->SR;uint8_t b;uint16_t next;
    if(s&(USART_SR_RXNE|USART_SR_ORE|USART_SR_NE|USART_SR_FE|USART_SR_PE)){
        b=(uint8_t)USART1->DR;
        if(s&(USART_SR_ORE|USART_SR_NE|USART_SR_FE|USART_SR_PE)){uart1_errors++;return;}
        next=(rh1+1)&511;
        if(next==rt1){uart1_errors++;faults|=F_UART_LOSS;}else{rx1[rh1]=b;rh1=next;}
    }
}
void USART2_IRQHandler(void)
{
    uint32_t s=USART2->SR;uint8_t b;uint16_t next;
    if(s&(USART_SR_RXNE|USART_SR_ORE|USART_SR_NE|USART_SR_FE|USART_SR_PE)){
        b=(uint8_t)USART2->DR;
        if(s&(USART_SR_ORE|USART_SR_NE|USART_SR_FE|USART_SR_PE))uart2_errors++;
        else{next=(rh2+1)&127;if(next==rt2)uart2_errors++;else{rx2[rh2]=b;rh2=next;}}
    }
    if((s&USART_SR_TXE) && (USART2->CR1&USART_CR1_TXEIE)){
        if(tt2==th2)USART2->CR1&=~USART_CR1_TXEIE;
        else{USART2->DR=tx2[tt2];tt2=(tt2+1)&1023;}
    }
}
int uart1_get(void){uint8_t b;if(rt1==rh1)return -1;b=rx1[rt1];rt1=(rt1+1)&511;return b;}
int uart2_get(void){uint8_t b;if(rt2==rh2)return -1;b=rx2[rt2];rt2=(rt2+1)&127;return b;}
int serial_write(const void *data,uint16_t n)
{
    const uint8_t *p=(const uint8_t *)data;uint16_t h=th2,i;
    if(n>((tt2-h-1)&1023)){tx_drops++;return 0;}
    for(i=0;i<n;i++){tx2[h]=p[i];h=(h+1)&1023;}
    __DMB();th2=h;USART2->CR1|=USART_CR1_TXEIE;return 1;
}
void hw_sample(void)
{
    static uint32_t sampled_at;
    uint16_t now[2];uint32_t sw[2],i,key=__get_PRIMASK(),dt;
    if(ops_ms-sampled_at>25)fault_or(F_TIMING);
    sampled_at=ops_ms;
    __disable_irq();now[0]=(uint16_t)TIM1->CNT;now[1]=(uint16_t)TIM2->CNT;sw[0]=raw[0];sw[1]=raw[1];__set_PRIMASK(key);
    for(i=0;i<2;i++){
        int32_t e;hardware[i]+=(uint16_t)(now[i]-last_timer[i]);last_timer[i]=now[i];
        e=(int32_t)(hardware[i]-sw[i])-count_reference[i];
        if(e>OPS_COUNTER_TOLERANCE || e< -OPS_COUNTER_TOLERANCE){
            if(bad_samples[i]<255)bad_samples[i]++;
            if(bad_samples[i]>=OPS_COUNTER_MISMATCH_SAMPLES)fault_or(1u<<i);
        }else bad_samples[i]=0;
    }
    dt=ops_ms-rate_at;
    if(dt>=100){
        for(i=0;i<2;i++){
            if((hardware[i]-rate_old[i])*1000u/dt>OPS_MAX_STEP_HZ_PER_AXIS)fault_or(4u<<i);
            rate_old[i]=hardware[i];
        }
        rate_at=ops_ms;
    }
}
void hw_snapshot(HwSnapshot *s)
{
    uint32_t i,a,b,key=__get_PRIMASK();__disable_irq();a=GPIOA->IDR;b=GPIOB->IDR;
    for(i=0;i<2;i++){
        s->count[i]=counts[i];s->raw[i]=raw[i];s->hardware[i]=hardware[i];s->index[i]=idx_count[i];s->dir_edges[i]=dir_edges[i];
    }
    s->faults=faults;s->uart1_errors=uart1_errors;s->uart2_errors=uart2_errors;s->tx_drops=tx_drops;
    __set_PRIMASK(key);
    s->step[0]=(a>>8)&1;s->step[1]=a&1;s->dir[0]=(a>>10)&1;s->dir[1]=(a>>11)&1;s->idx[0]=(b>>14)&1;s->idx[1]=(b>>15)&1;
}
void hw_clear_faults(void)
{
    uint32_t key=__get_PRIMASK();__disable_irq();faults=0;bad_samples[0]=bad_samples[1]=0;
    count_reference[0]=(int32_t)(hardware[0]-raw[0]);count_reference[1]=(int32_t)(hardware[1]-raw[1]);
    __set_PRIMASK(key);
}
void hw_watchdog_feed(void){IWDG->KR=0xaaaa;}
void hw_led(uint8_t on){GPIOC->BSRR=on?(1u<<29):(1u<<13);}
void test_drive_enable(void)
{
    GPIOA->BRR=(1u<<4)|(1u<<5);GPIOB->BRR=1u;
    pin_mode(GPIOA,4,2);pin_mode(GPIOA,5,2);pin_mode(GPIOB,0,2);
}
void test_drive(uint8_t bits)
{
    GPIOA->BSRR=(bits&1)?(1u<<4):(1u<<20);
    GPIOA->BSRR=(bits&2)?(1u<<5):(1u<<21);
    GPIOB->BSRR=(bits&4)?1u:(1u<<16);
}
void test_drive_disable(void){pin_mode(GPIOA,4,0);pin_mode(GPIOA,5,0);pin_mode(GPIOB,0,0);}
