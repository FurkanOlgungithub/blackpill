#include "dshot.h"

extern TIM_HandleTypeDef htim1;
extern TIM_HandleTypeDef htim2;
extern TIM_HandleTypeDef htim3;

extern DMA_HandleTypeDef hdma_tim1_ch1;
extern DMA_HandleTypeDef hdma_tim1_ch2;
extern DMA_HandleTypeDef hdma_tim2_ch1;
extern DMA_HandleTypeDef hdma_tim2_ch2_ch4;
extern DMA_HandleTypeDef hdma_tim3_ch3;
extern DMA_HandleTypeDef hdma_tim3_ch4_up;

uint32_t dshot_dma_buffer_m0[18];
uint32_t dshot_dma_buffer_m1[18];
uint32_t dshot_dma_buffer_m2[18];
uint32_t dshot_dma_buffer_m3[18];
uint32_t dshot_dma_buffer_m4[18];
uint32_t dshot_dma_buffer_m5[18];

volatile uint16_t dshot_target_m0 = 1048;
volatile uint16_t dshot_target_m1 = 1048;
volatile uint16_t dshot_target_m2 = 1048;
volatile uint16_t dshot_target_m3 = 1048;
volatile uint16_t dshot_target_m4 = 1048;
volatile uint16_t dshot_target_m5 = 1048;

volatile uint32_t dshot_erpm_m0 = 0;
volatile uint32_t dshot_erpm_m1 = 0;
volatile uint32_t dshot_erpm_m2 = 0;
volatile uint32_t dshot_erpm_m3 = 0;
volatile uint32_t dshot_erpm_m4 = 0;
volatile uint32_t dshot_erpm_m5 = 0;

volatile uint32_t dshot_telemetry_errors = 0;

void DSHOT_Init(void) {
    // Override Prescaler and ARR for 84MHz -> 300kHz DShot300
    // 84,000,000 / 300,000 = 280 -> ARR = 279
    htim2.Instance->PSC = 0; htim2.Instance->ARR = 279;
    htim3.Instance->PSC = 0; htim3.Instance->ARR = 279;
    htim1.Instance->PSC = 0; htim1.Instance->ARR = 279;

    // Start PWM outputs
    __HAL_TIM_SET_COMPARE(&htim2, TIM_CHANNEL_1, 0);
    __HAL_TIM_SET_COMPARE(&htim2, TIM_CHANNEL_2, 0);
    __HAL_TIM_SET_COMPARE(&htim3, TIM_CHANNEL_3, 0);
    __HAL_TIM_SET_COMPARE(&htim3, TIM_CHANNEL_4, 0);
    __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_1, 0);
    __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_2, 0);
    
    // Enable Preload (Shadow Register)
    __HAL_TIM_ENABLE_OCxPRELOAD(&htim2, TIM_CHANNEL_1);
    __HAL_TIM_ENABLE_OCxPRELOAD(&htim2, TIM_CHANNEL_2);
    __HAL_TIM_ENABLE_OCxPRELOAD(&htim3, TIM_CHANNEL_3);
    __HAL_TIM_ENABLE_OCxPRELOAD(&htim3, TIM_CHANNEL_4);
    __HAL_TIM_ENABLE_OCxPRELOAD(&htim1, TIM_CHANNEL_1);
    __HAL_TIM_ENABLE_OCxPRELOAD(&htim1, TIM_CHANNEL_2);

    HAL_TIM_PWM_Start(&htim2, TIM_CHANNEL_1);
    HAL_TIM_PWM_Start(&htim2, TIM_CHANNEL_2);
    HAL_TIM_PWM_Start(&htim3, TIM_CHANNEL_3);
    HAL_TIM_PWM_Start(&htim3, TIM_CHANNEL_4);
    HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_1);
    HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_2);
    
    // Enable DMA Requests
    __HAL_TIM_ENABLE_DMA(&htim2, TIM_DMA_CC1);
    __HAL_TIM_ENABLE_DMA(&htim2, TIM_DMA_CC2);
    __HAL_TIM_ENABLE_DMA(&htim3, TIM_DMA_CC3);
    __HAL_TIM_ENABLE_DMA(&htim3, TIM_DMA_CC4);
    __HAL_TIM_ENABLE_DMA(&htim1, TIM_DMA_CC1);
    __HAL_TIM_ENABLE_DMA(&htim1, TIM_DMA_CC2);
}

static uint16_t dshot_prepare_frame(uint16_t value, bool telemetry) {
    uint16_t frame = (value << 1); 
    uint16_t csum = 0;
    uint16_t csum_data = frame;
    for (int i = 0; i < 3; i++) {
        csum ^=  csum_data;
        csum_data >>= 4;
    }
    if (telemetry) {
        csum = ~csum;
    }
    csum &= 0xf;
    return (frame << 4) | csum;
}

void DSHOT_Write(uint16_t m0_val, uint16_t m1_val, uint16_t m2_val, uint16_t m3_val, uint16_t m4_val, uint16_t m5_val) {
    uint16_t frame_m0 = dshot_prepare_frame(m0_val, false);
    uint16_t frame_m1 = dshot_prepare_frame(m1_val, false);
    uint16_t frame_m2 = dshot_prepare_frame(m2_val, false);
    uint16_t frame_m3 = dshot_prepare_frame(m3_val, false);
    uint16_t frame_m4 = dshot_prepare_frame(m4_val, false);
    uint16_t frame_m5 = dshot_prepare_frame(m5_val, false);

    // ARR = 279. DShot 0: ~104 (37.5%), DShot 1: ~209 (75%)
    for (int i = 0; i < 16; i++) {
        dshot_dma_buffer_m0[i] = (frame_m0 & (0x8000 >> i)) ? 209 : 104;
        dshot_dma_buffer_m1[i] = (frame_m1 & (0x8000 >> i)) ? 209 : 104;
        dshot_dma_buffer_m2[i] = (frame_m2 & (0x8000 >> i)) ? 209 : 104;
        dshot_dma_buffer_m3[i] = (frame_m3 & (0x8000 >> i)) ? 209 : 104;
        dshot_dma_buffer_m4[i] = (frame_m4 & (0x8000 >> i)) ? 209 : 104;
        dshot_dma_buffer_m5[i] = (frame_m5 & (0x8000 >> i)) ? 209 : 104;
    }
    
    // Append zeros
    dshot_dma_buffer_m0[16] = 0; dshot_dma_buffer_m0[17] = 0;
    dshot_dma_buffer_m1[16] = 0; dshot_dma_buffer_m1[17] = 0;
    dshot_dma_buffer_m2[16] = 0; dshot_dma_buffer_m2[17] = 0;
    dshot_dma_buffer_m3[16] = 0; dshot_dma_buffer_m3[17] = 0;
    dshot_dma_buffer_m4[16] = 0; dshot_dma_buffer_m4[17] = 0;
    dshot_dma_buffer_m5[16] = 0; dshot_dma_buffer_m5[17] = 0;

    // Fast DMA Triggering
    // M0: TIM2_CH1 -> DMA1 Stream 5 (HIFCR_CTCIF5)
    hdma_tim2_ch1.Instance->CR &= ~DMA_SxCR_EN;
    while((hdma_tim2_ch1.Instance->CR & DMA_SxCR_EN));
    DMA1->HIFCR = DMA_HIFCR_CTCIF5 | DMA_HIFCR_CHTIF5 | DMA_HIFCR_CTEIF5 | DMA_HIFCR_CDMEIF5 | DMA_HIFCR_CFEIF5;
    hdma_tim2_ch1.Instance->NDTR = 18;
    hdma_tim2_ch1.Instance->M0AR = (uint32_t)dshot_dma_buffer_m0;
    hdma_tim2_ch1.Instance->PAR = (uint32_t)&htim2.Instance->CCR1;
    hdma_tim2_ch1.Instance->CR |= DMA_SxCR_EN;

    // M1: TIM2_CH2 -> DMA1 Stream 6 (HIFCR_CTCIF6)
    hdma_tim2_ch2_ch4.Instance->CR &= ~DMA_SxCR_EN;
    while((hdma_tim2_ch2_ch4.Instance->CR & DMA_SxCR_EN));
    DMA1->HIFCR = DMA_HIFCR_CTCIF6 | DMA_HIFCR_CHTIF6 | DMA_HIFCR_CTEIF6 | DMA_HIFCR_CDMEIF6 | DMA_HIFCR_CFEIF6;
    hdma_tim2_ch2_ch4.Instance->NDTR = 18;
    hdma_tim2_ch2_ch4.Instance->M0AR = (uint32_t)dshot_dma_buffer_m1;
    hdma_tim2_ch2_ch4.Instance->PAR = (uint32_t)&htim2.Instance->CCR2;
    hdma_tim2_ch2_ch4.Instance->CR |= DMA_SxCR_EN;

    // M2: TIM3_CH3 -> DMA1 Stream 7 (HIFCR_CTCIF7)
    hdma_tim3_ch3.Instance->CR &= ~DMA_SxCR_EN;
    while((hdma_tim3_ch3.Instance->CR & DMA_SxCR_EN));
    DMA1->HIFCR = DMA_HIFCR_CTCIF7 | DMA_HIFCR_CHTIF7 | DMA_HIFCR_CTEIF7 | DMA_HIFCR_CDMEIF7 | DMA_HIFCR_CFEIF7;
    hdma_tim3_ch3.Instance->NDTR = 18;
    hdma_tim3_ch3.Instance->M0AR = (uint32_t)dshot_dma_buffer_m2;
    hdma_tim3_ch3.Instance->PAR = (uint32_t)&htim3.Instance->CCR3;
    hdma_tim3_ch3.Instance->CR |= DMA_SxCR_EN;

    // M3: TIM3_CH4 -> DMA1 Stream 2 (LIFCR_CTCIF2)
    hdma_tim3_ch4_up.Instance->CR &= ~DMA_SxCR_EN;
    while((hdma_tim3_ch4_up.Instance->CR & DMA_SxCR_EN));
    DMA1->LIFCR = DMA_LIFCR_CTCIF2 | DMA_LIFCR_CHTIF2 | DMA_LIFCR_CTEIF2 | DMA_LIFCR_CDMEIF2 | DMA_LIFCR_CFEIF2;
    hdma_tim3_ch4_up.Instance->NDTR = 18;
    hdma_tim3_ch4_up.Instance->M0AR = (uint32_t)dshot_dma_buffer_m3;
    hdma_tim3_ch4_up.Instance->PAR = (uint32_t)&htim3.Instance->CCR4;
    hdma_tim3_ch4_up.Instance->CR |= DMA_SxCR_EN;

    // M5: TIM1_CH1 -> DMA2 Stream 1 (LIFCR_CTCIF1)
    hdma_tim1_ch1.Instance->CR &= ~DMA_SxCR_EN;
    while((hdma_tim1_ch1.Instance->CR & DMA_SxCR_EN));
    DMA2->LIFCR = DMA_LIFCR_CTCIF1 | DMA_LIFCR_CHTIF1 | DMA_LIFCR_CTEIF1 | DMA_LIFCR_CDMEIF1 | DMA_LIFCR_CFEIF1;
    hdma_tim1_ch1.Instance->NDTR = 18;
    hdma_tim1_ch1.Instance->M0AR = (uint32_t)dshot_dma_buffer_m5;
    hdma_tim1_ch1.Instance->PAR = (uint32_t)&htim1.Instance->CCR1;
    hdma_tim1_ch1.Instance->CR |= DMA_SxCR_EN;

    // M4: TIM1_CH2 -> DMA2 Stream 2 (LIFCR_CTCIF2)
    hdma_tim1_ch2.Instance->CR &= ~DMA_SxCR_EN;
    while((hdma_tim1_ch2.Instance->CR & DMA_SxCR_EN));
    DMA2->LIFCR = DMA_LIFCR_CTCIF2 | DMA_LIFCR_CHTIF2 | DMA_LIFCR_CTEIF2 | DMA_LIFCR_CDMEIF2 | DMA_LIFCR_CFEIF2;
    hdma_tim1_ch2.Instance->NDTR = 18;
    hdma_tim1_ch2.Instance->M0AR = (uint32_t)dshot_dma_buffer_m4;
    hdma_tim1_ch2.Instance->PAR = (uint32_t)&htim1.Instance->CCR2;
    hdma_tim1_ch2.Instance->CR |= DMA_SxCR_EN;
}

void DSHOT_Set_Targets(uint16_t m0, uint16_t m1, uint16_t m2, uint16_t m3, uint16_t m4, uint16_t m5) {
    dshot_target_m0 = m0;
    dshot_target_m1 = m1;
    dshot_target_m2 = m2;
    dshot_target_m3 = m3;
    dshot_target_m4 = m4;
    dshot_target_m5 = m5;
}

void DShot_DisarmAll(void) {
    DSHOT_Set_Targets(0, 0, 0, 0, 0, 0);
    DSHOT_Write(0, 0, 0, 0, 0, 0);
}
