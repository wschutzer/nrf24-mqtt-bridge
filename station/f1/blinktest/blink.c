/* bme280 station (Blue Pill) bring-up test: blink PC13, app at 0x08002000 (after dapboot). */
#include <stdint.h>
#define REG(a) (*(volatile uint32_t *)(a))
#define RCC_APB2ENR REG(0x40021018)
#define GPIOC_CRH   REG(0x40011004)
#define GPIOC_ODR   REG(0x4001100C)
#define SCB_VTOR    REG(0xE000ED08)
extern uint32_t _estack;
void reset(void);
__attribute__((section(".vectors"), used)) const void *vectors[] = { &_estack, reset };
volatile uint32_t blink_count;               /* readable over SWD */
void reset(void) {
    SCB_VTOR = 0x08002000;
    RCC_APB2ENR |= 1u << 4;                   /* GPIOC clock */
    GPIOC_CRH = (GPIOC_CRH & ~(0xFu << 20)) | (0x6u << 20);   /* PC13 open-drain out 2 MHz */
    for (;;) {
        GPIOC_ODR ^= 1u << 13;
        blink_count++;
        for (volatile uint32_t i = 0; i < 400000; i++) ;      /* ~0.25 s at 8 MHz HSI */
    }
}
