#include "bootloader.h"
#include "stm32f1xx_hal.h"

#define CMD_READ    0x03u
#define CMD_WREN    0x06u
#define CMD_RDSR1   0x05u
#define CMD_PP      0x02u
#define CMD_REL_PD  0xABu

#define SR_BUSY     (1u << 0)

#define MO_MAGIC  0u
#define MO_UPD    6u
#define MO_SIZE   8u

#define CS_GPIO_PORT GPIOB
#define CS_GPIO_PIN  GPIO_PIN_12

extern SPI_HandleTypeDef hspi2;

static inline void dly(volatile uint32_t n) { while (n--) __NOP(); }


static inline void CS0(void) { HAL_GPIO_WritePin(CS_GPIO_PORT, CS_GPIO_PIN, GPIO_PIN_RESET); }
static inline void CS1(void) { HAL_GPIO_WritePin(CS_GPIO_PORT, CS_GPIO_PIN, GPIO_PIN_SET);   }

static inline void spi_wait_not_busy(void)
{
    while (__HAL_SPI_GET_FLAG(&hspi2, SPI_FLAG_BSY)) {}
}

static inline uint8_t txrx(uint8_t v)
{
    uint8_t rx = 0xFF;
    (void)HAL_SPI_TransmitReceive(&hspi2, &v, &rx, 1u, HAL_MAX_DELAY);
    return rx;
}

static inline void end_xfer(void)
{
    spi_wait_not_busy();
    CS1();
}

static inline uint8_t w_rdsr1(void)
{
    uint8_t r;
    CS0(); (void)txrx(CMD_RDSR1); r = txrx(0xFF); end_xfer();
    return r;
}
static inline void w_wait(void)
{
    while (w_rdsr1() & SR_BUSY) {}
}

static void w_wake(void)
{
    CS1(); dly(200000);
    CS0(); (void)txrx(CMD_REL_PD);
    (void)txrx(0xFF); (void)txrx(0xFF); (void)txrx(0xFF); (void)txrx(0xFF);
    end_xfer();
    dly(80000);
}

static void w_read(uint32_t a, uint8_t *p, uint32_t n)
{
    CS0();
    (void)txrx(CMD_READ);
    (void)txrx((uint8_t)(a >> 16));
    (void)txrx((uint8_t)(a >>  8));
    (void)txrx((uint8_t)(a >>  0));
    while (n--) *p++ = txrx(0xFF);
    end_xfer();
}

static void w_pp_byte(uint32_t a, uint8_t v)
{
    w_wait();
    CS0(); (void)txrx(CMD_WREN); end_xfer();

    CS0();
    (void)txrx(CMD_PP);
    (void)txrx((uint8_t)(a >> 16));
    (void)txrx((uint8_t)(a >>  8));
    (void)txrx((uint8_t)(a >>  0));
    (void)txrx(v);
    end_xfer();
    w_wait();
}

static inline void flash_clear_flags(void)
{
#if defined(FLASH_FLAG_EOP)
    __HAL_FLASH_CLEAR_FLAG(FLASH_FLAG_EOP | FLASH_FLAG_PGERR | FLASH_FLAG_WRPERR);
#else
    __HAL_FLASH_CLEAR_FLAG(FLASH_FLAG_PGERR | FLASH_FLAG_WRPERR);
#endif
}

static int flash_erase_range(uint32_t start_addr, uint32_t size)
{  
    if (size == 0u) return 0;

    uint32_t first = start_addr & ~(FLASH_PAGE_SIZE - 1u);
    uint32_t last  = (start_addr + size + (FLASH_PAGE_SIZE - 1u)) & ~(FLASH_PAGE_SIZE - 1u);

    for (uint32_t addr = first; addr < last; addr += FLASH_PAGE_SIZE)
    {
        FLASH_EraseInitTypeDef ei = {0};
        uint32_t page_error = 0xFFFFFFFFu;

        ei.TypeErase   = FLASH_TYPEERASE_PAGES;
        ei.PageAddress = addr;
        ei.NbPages     = 1;

        flash_clear_flags();

        HAL_StatusTypeDef st = HAL_FLASHEx_Erase(&ei, &page_error);
        if (st != HAL_OK) {
            (void)HAL_FLASH_GetError(); 
            return -1;
        }
        if (page_error != 0xFFFFFFFFu) {
            return -2;
        }

         if (*(volatile uint32_t*)addr != 0xFFFFFFFFu) return -3;
        
         dly(10000);
    }

    return 0;
}

static int flash_prog_halfword(uint32_t addr, uint16_t hw)
{
    flash_clear_flags();
    return (HAL_FLASH_Program(FLASH_TYPEPROGRAM_HALFWORD, addr, hw) == HAL_OK) ? 0 : -1;
}

__noreturn static void jump_app(void) { 
    uint32_t sp = *(volatile uint32_t*)(APP_START_ADDR + 0u); 
    uint32_t rh = *(volatile uint32_t*)(APP_START_ADDR + 4u); 
    
    if ((sp & 0x2FFE0000u) != 0x20000000u) while(1){} 
    
    if ((rh & 1u) == 0u) while(1){} 
 
    __disable_irq(); 
    
    SCB->VTOR = APP_START_ADDR; 
    
    __set_MSP(sp); 
    
    SysTick->CTRL = 0;
    SysTick->LOAD = 0;
    SysTick->VAL  = 0;
    
    __DSB();
    __ISB();
    
    //__enable_irq(); 
    ((void(*)(void))rh)(); 
    
    while(1){} 
}

static inline uint32_t u32le(const uint8_t *p)
{
    return (uint32_t)p[0] | ((uint32_t)p[1] << 8) | ((uint32_t)p[2] << 16) | ((uint32_t)p[3] << 24);
}

static inline int vec_ok(const uint8_t *v)
{
    uint32_t sp = u32le(&v[0]);
    uint32_t rh = u32le(&v[4]);

    if ((sp & 0x2FFE0000u) != 0x20000000u) return -1;
    if ((rh & 1u) == 0u) return -1;

    rh &= ~1u;
    if (rh < MCU_FLASH_BASE || rh > MCU_FLASH_END) return -1;
    return 0;
}

void boot_main(void)
{
    w_wake();

    uint8_t m[16];
    w_read(META_BASE_ADDR, m, 16u);

    uint32_t magic   = u32le(&m[MO_MAGIC]);
    uint8_t  upd     = m[MO_UPD];
    uint32_t fw_size = u32le(&m[MO_SIZE]);

    if (magic != FWSTORE_META_MAGIC || upd != 0x00u || fw_size == 0u) jump_app();

    uint8_t applied = 0xFFu;
    w_read(APPLIED_MARKER_ADDR, &applied, 1u);
    if (applied == 0x00u) jump_app();

    if (APP_START_ADDR < MCU_FLASH_BASE) jump_app();
    if ((APP_START_ADDR + fw_size) > MCU_FLASH_END) jump_app();

    uint8_t v[8];
    w_read(FW_BASE_ADDR, v, 8u);
    if (vec_ok(v) != 0) { w_wake(); w_read(FW_BASE_ADDR, v, 8u); }
    if (vec_ok(v) != 0) jump_app();

    __disable_irq();
    (void)HAL_FLASH_Unlock();

    if (flash_erase_range(APP_START_ADDR, fw_size ) != 0) {
        (void)HAL_FLASH_Lock();
        jump_app();
    }

    uint8_t  buf[256];
    uint32_t dst = APP_START_ADDR;
    uint32_t src = FW_BASE_ADDR;
    uint32_t rem = fw_size;

    while (rem) {
        uint32_t chunk = (rem > sizeof(buf)) ? (uint32_t)sizeof(buf) : rem;
        w_read(src, buf, chunk);

        uint32_t i = 0;
        (void)HAL_FLASH_Unlock();
        while (i < chunk) {
            
            uint16_t hw;
            if (i + 1u < chunk) {
                hw = (uint16_t)buf[i] | ((uint16_t)buf[i + 1u] << 8);
                i += 2u;
            } else {
                hw = (uint16_t)buf[i] | (0xFFu << 8);
                i += 1u;
            }

            if (flash_prog_halfword(dst, hw) != 0) {
                (void)HAL_FLASH_Lock();
                jump_app();
            }
            dst += 2u;
        }

        src += chunk;
        rem -= chunk;
    }

    (void)HAL_FLASH_Lock();

     w_read(APPLIED_MARKER_ADDR, &applied, 1u);
     if (applied == 0xFFu) w_pp_byte(APPLIED_MARKER_ADDR, 0x00u);

    jump_app();
}
