#pragma once
#include <cstdint>
struct timer_callback_args_t{};
#define GPT_TIMER 1
#define TIMER_MODE_PERIODIC 1
struct FspTimer {
 static int8_t get_available_timer(uint8_t&){return 0;}
 bool begin(int,uint8_t,int8_t,float,float,void(*)(timer_callback_args_t*)){return true;}
 bool setup_overflow_irq(){return true;}
 bool open(){return true;}
 bool start(){return true;}
};
