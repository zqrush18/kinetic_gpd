/**
 * Copyright (c) 2014 - 2021, Nordic Semiconductor ASA
 *
 * All rights reserved.
 *
 * Redistribution and use in source and binary forms, with or without modification,
 * are permitted provided that the following conditions are met:
 *
 * 1. Redistributions of source code must retain the above copyright notice, this
 *    list of conditions and the following disclaimer.
 *
 * 2. Redistributions in binary form, except as embedded into a Nordic
 *    Semiconductor ASA integrated circuit in a product or a software update for
 *    such product, must reproduce the above copyright notice, this list of
 *    conditions and the following disclaimer in the documentation and/or other
 *    materials provided with the distribution.
 *
 * 3. Neither the name of Nordic Semiconductor ASA nor the names of its
 *    contributors may be used to endorse or promote products derived from this
 *    software without specific prior written permission.
 *
 * 4. This software, with or without modification, must only be used with a
 *    Nordic Semiconductor ASA integrated circuit.
 *
 * 5. Any software provided in binary form under this license must not be reverse
 *    engineered, decompiled, modified and/or disassembled.
 *
 * THIS SOFTWARE IS PROVIDED BY NORDIC SEMICONDUCTOR ASA "AS IS" AND ANY EXPRESS
 * OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO, THE IMPLIED WARRANTIES
 * OF MERCHANTABILITY, NONINFRINGEMENT, AND FITNESS FOR A PARTICULAR PURPOSE ARE
 * DISCLAIMED. IN NO EVENT SHALL NORDIC SEMICONDUCTOR ASA OR CONTRIBUTORS BE
 * LIABLE FOR ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR
 * CONSEQUENTIAL DAMAGES (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE
 * GOODS OR SERVICES; LOSS OF USE, DATA, OR PROFITS; OR BUSINESS INTERRUPTION)
 * HOWEVER CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT
 * LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN ANY WAY OUT
 * OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE POSSIBILITY OF SUCH DAMAGE.
 *
 */
#include "nrf_esb.h"

#include <stdbool.h>
#include <stdint.h>
#include <string.h>
#include "sdk_common.h"
#include "nrf.h"
#include "nrf_error.h"
#include "nrf_esb_error_codes.h"
#include "nrf_delay.h"
#include "nrf_gpio.h"
#include "boards.h"
#include "app_util.h"

#include "nrf_crypto.h"


#define NRF_CRYPTO_MBEDTLS_AES_IV_SIZE  (16)
#define RESET_MEMORY_TEST_BYTE  (0x0DUL)        /**< Known sequence written to a special register to check if this wake up is from System OFF. */
#define RAM_RETENTION_OFF       (0x00000003UL)  /**< The flag used to turn off RAM retention on nRF52. */

#define BTN_PRESSED     0                       /**< Value of a pressed button. */
#define BTN_RELEASED    1                       /**< Value of a released button. */

#define BD_ADDR_OFFS                (3)     /* BLE device address offest of the beacon advertising pdu. */
#define BD_SEQUENCE_OFFS						(13)
#define BD_KEY_OFFS									(17)
#define BD_AES_OFFS									(18)
#define M_BD_ADDR_SIZE              (6)     /* BLE device address size. */

//#define NRF_ESB_LEGACY

/*lint -save -esym(40, BUTTON_1) -esym(40, BUTTON_2) -esym(40, BUTTON_3) -esym(40, BUTTON_4) -esym(40, LED_1) -esym(40, LED_2) -esym(40, LED_3) -esym(40, LED_4) */

static uint32_t button_state_1;
static uint32_t button_state_2;
static uint32_t button_state_3;
static uint32_t button_state_4;
static volatile bool esb_completed = false;
static uint8_t m_adv_pdu[40];               /* The RAM representation of the advertising PDU. */
static uint32_t m_time_us; 

static uint8_t m_key[32] = {0xA5,0xD5,0xAA,0xEF,0x2C,0x0B,0x4F,0x25,0x37,0xB8,0xA5,0xE6,0x3A,0xB9,0x6C,0x27};

static uint8_t   m_iv[NRF_CRYPTO_MBEDTLS_AES_IV_SIZE] = {0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0};



static bool volatile m_radio_isr_called;    /* Indicates that the radio ISR has executed. */
static bool volatile m_rtc_isr_called;      /* Indicates that the RTC ISR has executed. */
void system_off( void )
{	
#ifdef NRF51
    NRF_POWER->RAMON |= (POWER_RAMON_OFFRAM0_RAM0Off << POWER_RAMON_OFFRAM0_Pos) |
                        (POWER_RAMON_OFFRAM1_RAM1Off << POWER_RAMON_OFFRAM1_Pos);
#endif //NRF51
#ifdef NRF52
    NRF_POWER->RAM[0].POWER = RAM_RETENTION_OFF;
    NRF_POWER->RAM[1].POWER = RAM_RETENTION_OFF;
    NRF_POWER->RAM[2].POWER = RAM_RETENTION_OFF;
    NRF_POWER->RAM[3].POWER = RAM_RETENTION_OFF;
    NRF_POWER->RAM[4].POWER = RAM_RETENTION_OFF;
    NRF_POWER->RAM[5].POWER = RAM_RETENTION_OFF;
    NRF_POWER->RAM[6].POWER = RAM_RETENTION_OFF;
    NRF_POWER->RAM[7].POWER = RAM_RETENTION_OFF;
#endif //NRF52

    // Turn off LEDs before sleeping to conserve energy.
    bsp_board_leds_off();

    // Set nRF5 into System OFF. Reading out value and looping after setting the register
    // to guarantee System OFF in nRF52.
    NRF_POWER->SYSTEMOFF = 0x1;
    (void) NRF_POWER->SYSTEMOFF;
    while (true);
}

void hal_clock_lfclk_enable(void)
{
    NRF_CLOCK->LFCLKSRC = CLOCK_LFCLKSRC_SRC_RC;
    NRF_CLOCK->TASKS_LFCLKSTART = 1;
}

void hal_clock_hfclk_enable(void)
{
    NRF_CLOCK->TASKS_HFCLKSTART = 1;
}


void hal_clock_hfclk_disable()
{
    NRF_CLOCK->TASKS_HFCLKSTOP = 1;
}
/* Waits for the next NVIC event.
 */
#ifdef __GNUC__
static void __INLINE cpu_wfe(void)
#else
static void __forceinline cpu_wfe(void)
#endif
{
    __WFE();
    __SEV();
    __WFE();
}

void RADIO_IRQHandler(void)
{
    NRF_RADIO->EVENTS_DISABLED = 0;
    m_radio_isr_called = true;    
}

void RTC0_IRQHandler(void)
{
    NRF_RTC0->EVTENCLR = (RTC_EVTENCLR_COMPARE0_Enabled << RTC_EVTENCLR_COMPARE0_Pos);
    NRF_RTC0->INTENCLR = (RTC_INTENCLR_COMPARE0_Enabled << RTC_INTENCLR_COMPARE0_Pos);
    NRF_RTC0->EVENTS_COMPARE[0] = 0;
    
    m_rtc_isr_called = true;    
}


void clocks_start( void )
{
    // Start HFCLK and wait for it to start.
    NRF_CLOCK->EVENTS_HFCLKSTARTED = 0;
    NRF_CLOCK->TASKS_HFCLKSTART = 1;
    while (NRF_CLOCK->EVENTS_HFCLKSTARTED == 0);
}


uint8_t access_address[4] = {0xD6, 0xBE, 0x89, 0x8E};
uint8_t seed[3] = {0x55, 0x55, 0x55};


/**@brief The maximum possible length in device discovery mode. */
#define DD_MAX_PAYLOAD_LENGTH         (31 + 6)


/**@brief The default SHORTS configuration. */
#define DEFAULT_RADIO_SHORTS                                             \
(                                                                        \
    (RADIO_SHORTS_READY_START_Enabled << RADIO_SHORTS_READY_START_Pos) | \
    (RADIO_SHORTS_END_DISABLE_Enabled << RADIO_SHORTS_END_DISABLE_Pos)   \
)


/**@brief The default CRC init polynominal. 

   @note Written in little endian but stored in big endian, because the BLE spec. prints
         is in little endian but the HW stores it in big endian. */
#define CRC_POLYNOMIAL_INIT_SETTINGS  ((0x5B << 0) | (0x06 << 8) | (0x00 << 16))


/**@brief This macro converts the given channel index to a freuency
          offset (i.e. offset from 2400 MHz).

  @param index - the channel index to be converted into frequency offset.
  
  @return The frequency offset for the given index. */
#define CHANNEL_IDX_TO_FREQ_OFFS(index) \
    (((index) == 37)?\
        (2)\
        :\
            (((index) == 38)?\
                (26)\
            :\
                (((index) == 39)?\
                    (80)\
                :\
                    ((/*((index) >= 0) &&*/ ((index) <= 10))?\
                        ((index)*2 + 4)\
                    :\
                        ((index)*2 + 6)))))
                        

void hal_radio_channel_index_set(uint8_t channel_index)
{
    NRF_RADIO->FREQUENCY = CHANNEL_IDX_TO_FREQ_OFFS(channel_index);
    NRF_RADIO->DATAWHITEIV = channel_index;
}

/* Initializes the beacon advertising PDU.
 */
static void m_beacon_pdu_init(uint8_t * p_beacon_pdu)
{
    p_beacon_pdu[0] = 0x42;
    p_beacon_pdu[1] = 0;
    p_beacon_pdu[2] = 0;
}

/* Sets the BLE address field in the sensor beacon PDU.
 */
static void m_beacon_pdu_bd_addr_default_set(uint8_t * p_beacon_pdu)
{
    if ( ( NRF_FICR->DEVICEADDR[0]           != 0xFFFFFFFF)
    ||   ((NRF_FICR->DEVICEADDR[1] & 0xFFFF) != 0xFFFF) )
    {
//        p_beacon_pdu[BD_ADDR_OFFS    ] = (NRF_FICR->DEVICEADDR[0]      ) & 0xFF;
//        p_beacon_pdu[BD_ADDR_OFFS + 1] = (NRF_FICR->DEVICEADDR[0] >>  8) & 0xFF;
//        p_beacon_pdu[BD_ADDR_OFFS + 2] = (NRF_FICR->DEVICEADDR[0] >> 16) & 0xFF;
//        p_beacon_pdu[BD_ADDR_OFFS + 3] = (NRF_FICR->DEVICEADDR[0] >> 24)       ;
//        p_beacon_pdu[BD_ADDR_OFFS + 4] = 0x86;
//        p_beacon_pdu[BD_ADDR_OFFS + 5] = 0xEB;
		    p_beacon_pdu[BD_ADDR_OFFS 	 ] = 0x67;	    
			  p_beacon_pdu[BD_ADDR_OFFS + 1] = 0x9D;
			  p_beacon_pdu[BD_ADDR_OFFS + 2] = 0x03;
			  p_beacon_pdu[BD_ADDR_OFFS + 3] = 0x00;
			  p_beacon_pdu[BD_ADDR_OFFS + 4] = 0x15;
			  p_beacon_pdu[BD_ADDR_OFFS + 5] = 0xE2;
    }
    else
    {
        static const uint8_t random_bd_addr[M_BD_ADDR_SIZE] = {0xE2, 0xA3, 0x01, 0xE7, 0x61, 0xF7};
        memcpy(&(p_beacon_pdu[3]), &(random_bd_addr[0]), M_BD_ADDR_SIZE);
    }
    
    p_beacon_pdu[1] = (p_beacon_pdu[1] == 0) ? M_BD_ADDR_SIZE : p_beacon_pdu[1];
}

static void u_crypt_aes(uint8_t * plain_in, uint8_t * plain_out)
{
	  ret_code_t  ret_val;
	  size_t len_out;
	  nrf_crypto_aes_context_t cbc_mac_128_ctx;
	
    memset(plain_out, 0, 16);	
	
	  ret_val = nrf_crypto_aes_init(&cbc_mac_128_ctx,
                                  &g_nrf_crypto_aes_cbc_128_info,
                                  NRF_CRYPTO_ENCRYPT);
	  
    APP_ERROR_CHECK(ret_val);

		 /* Set encryption key */
    ret_val = nrf_crypto_aes_key_set(&cbc_mac_128_ctx, m_key);
	
	  APP_ERROR_CHECK(ret_val);

    ret_val = nrf_crypto_aes_iv_set(&cbc_mac_128_ctx, m_iv);
    APP_ERROR_CHECK(ret_val);
	
	  len_out = 16;
  	
		ret_val = nrf_crypto_aes_finalize(&cbc_mac_128_ctx,
                                      (uint8_t *)plain_in,
                                      16,
                                      (uint8_t *)plain_out,
                                      &len_out);
    APP_ERROR_CHECK(ret_val);

    ret_val = nrf_crypto_aes_uninit(&cbc_mac_128_ctx);
    APP_ERROR_CHECK(ret_val);
		
}


static void xor_128bit(uint8_t * data1_ptr, uint8_t * data2_ptr)
{
    uint8_t i;

    for(i=0;i<16;i++)
    {
        data1_ptr[i] ^= data2_ptr[i];
		}
}	

static void u_crypt_aes_ccm_packet(void)
{
		uint8_t nonce[13];
		uint8_t input_data[16] = {0x00,0x09,0x0C,0xFF,0xDA,0x03,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00};
		uint8_t b0_tmp[16];
		uint8_t a0_tmp[16];
		uint8_t xx_tmp[16];
		
		memset(nonce, 0, 13);
		memcpy(nonce, &(m_adv_pdu[BD_ADDR_OFFS]),6);
		//memcpy(nonce+6, (uint8_t *)m_boot_cnt, 4);
		nonce[6] = m_adv_pdu[BD_SEQUENCE_OFFS];
		nonce[7] = m_adv_pdu[BD_SEQUENCE_OFFS+1];
		nonce[8] = m_adv_pdu[BD_SEQUENCE_OFFS+2];
		nonce[9] = m_adv_pdu[BD_SEQUENCE_OFFS+3];
		input_data[6] = m_adv_pdu[BD_SEQUENCE_OFFS];
		input_data[7] = m_adv_pdu[BD_SEQUENCE_OFFS+1];
		input_data[8] = m_adv_pdu[BD_SEQUENCE_OFFS+2];
		input_data[9] = m_adv_pdu[BD_SEQUENCE_OFFS+3];
		input_data[10] = m_adv_pdu[BD_KEY_OFFS];;
		memset(b0_tmp ,0 , sizeof(b0_tmp));
		memset(a0_tmp ,0 , sizeof(a0_tmp));
		b0_tmp[0] = 0x49;
		memcpy(b0_tmp+1,nonce,13);
		u_crypt_aes(b0_tmp,xx_tmp);
		xor_128bit(xx_tmp,input_data);
		u_crypt_aes(xx_tmp,b0_tmp);
				
		a0_tmp[0] = 0x01;
		memcpy(a0_tmp+1,nonce,13);
		u_crypt_aes(a0_tmp,xx_tmp);
		xor_128bit(b0_tmp,xx_tmp);
		
		memcpy(&(m_adv_pdu[BD_AES_OFFS]),b0_tmp,4);		
}	


/* Resets the sensor data of the sensor beacon PDU.
 */
static void m_beacon_pdu_data_set(uint8_t * p_beacon_pdu)
{
    static uint8_t beacon_temp_only[13] = 
    {
        0x0C,
        0xFF,0xDA,0x03,
        0x05,0x06,0x00,0x00,									//sequence num
        0x04,																	//key status		
				0x00,0x00,0x00,0x00,									//calculated signature
    };
    memcpy(&(p_beacon_pdu[3 + M_BD_ADDR_SIZE]), &(beacon_temp_only[0]), sizeof(beacon_temp_only));
    p_beacon_pdu[1] = M_BD_ADDR_SIZE + sizeof(beacon_temp_only);
}
   


uint32_t radio_init( void )
{

    NRF_RADIO->SHORTS = DEFAULT_RADIO_SHORTS;
    
    NRF_RADIO->PCNF0 =   (((1UL) << RADIO_PCNF0_S0LEN_Pos) & RADIO_PCNF0_S0LEN_Msk)
                       | (((2UL) << RADIO_PCNF0_S1LEN_Pos) & RADIO_PCNF0_S1LEN_Msk)
                       | (((6UL) << RADIO_PCNF0_LFLEN_Pos) & RADIO_PCNF0_LFLEN_Msk);

    NRF_RADIO->PCNF1 =   (((RADIO_PCNF1_ENDIAN_Little)        << RADIO_PCNF1_ENDIAN_Pos) & RADIO_PCNF1_ENDIAN_Msk)
                       | (((3UL)                              << RADIO_PCNF1_BALEN_Pos)  & RADIO_PCNF1_BALEN_Msk)
                       | (((0UL)                              << RADIO_PCNF1_STATLEN_Pos)& RADIO_PCNF1_STATLEN_Msk)
                       | ((((uint32_t)DD_MAX_PAYLOAD_LENGTH)  << RADIO_PCNF1_MAXLEN_Pos) & RADIO_PCNF1_MAXLEN_Msk)
                       | ((RADIO_PCNF1_WHITEEN_Enabled << RADIO_PCNF1_WHITEEN_Pos) & RADIO_PCNF1_WHITEEN_Msk);
    
    /* The CRC polynomial is fixed, and is set here. */
    /* The CRC initial value may change, and is set by */
    /* higher level modules as needed. */
    NRF_RADIO->CRCPOLY = (uint32_t)CRC_POLYNOMIAL_INIT_SETTINGS;
    NRF_RADIO->CRCCNF = (((RADIO_CRCCNF_SKIPADDR_Skip) << RADIO_CRCCNF_SKIPADDR_Pos) & RADIO_CRCCNF_SKIPADDR_Msk)
                      | (((RADIO_CRCCNF_LEN_Three)      << RADIO_CRCCNF_LEN_Pos)       & RADIO_CRCCNF_LEN_Msk);

    NRF_RADIO->RXADDRESSES  = ( (RADIO_RXADDRESSES_ADDR0_Enabled) << RADIO_RXADDRESSES_ADDR0_Pos);

    NRF_RADIO->MODE    = ((RADIO_MODE_MODE_Ble_1Mbit) << RADIO_MODE_MODE_Pos) & RADIO_MODE_MODE_Msk;

    NRF_RADIO->TIFS = 150;

    NRF_RADIO->PREFIX0 = access_address[3];
    NRF_RADIO->BASE0   = ( (((uint32_t)access_address[2]) << 24) 
                         | (((uint32_t)access_address[1]) << 16)
                         | (((uint32_t)access_address[0]) << 8) );

    NRF_RADIO->CRCINIT = ((uint32_t)seed[0]) | ((uint32_t)seed[1])<<8 | ((uint32_t)seed[2])<<16;

    NRF_RADIO->INTENSET = (RADIO_INTENSET_DISABLED_Enabled << RADIO_INTENSET_DISABLED_Pos);
		return NRF_SUCCESS;
}

void hal_radio_send(uint8_t *p_data)
{
    NRF_RADIO->PACKETPTR = (uint32_t)&(p_data[0]);
    NRF_RADIO->EVENTS_DISABLED = 0;
	
		NVIC_ClearPendingIRQ(RADIO_IRQn);
    NVIC_EnableIRQ(RADIO_IRQn);
    NRF_RADIO->TASKS_TXEN = 1;
}

/* Sends an advertising PDU on the given channel index.
 */
static void send_one_packet(uint8_t channel_index)
{
    uint8_t i;
    
    m_radio_isr_called = false;
    hal_radio_channel_index_set(channel_index);
    hal_radio_send(m_adv_pdu);
    while ( !m_radio_isr_called )
    {
        cpu_wfe();
    }
    
    for ( i = 0; i < 9; i++ )
    {
        __NOP();
    }
}


uint32_t gpio_check_and_esb_tx()
{
    button_state_1 = nrf_gpio_pin_read(BUTTON_1);
    button_state_2 = nrf_gpio_pin_read(BUTTON_2);
    button_state_3 = nrf_gpio_pin_read(BUTTON_3);
    button_state_4 = nrf_gpio_pin_read(BUTTON_4);
    if (button_state_1 == BTN_PRESSED)
    {
       // tx_payload.data[0] |= 1 << 0;
    }
    if (button_state_2 == BTN_PRESSED)
    {
       // tx_payload.data[0] |= 1 << 1;
    }
    if (button_state_3 == BTN_PRESSED)
    {
       // tx_payload.data[0] |= 1 << 2;
    }
    if (button_state_4 == BTN_PRESSED)
    {
      //  tx_payload.data[0] |= 1 << 3;
    }
    if ((button_state_1 + button_state_2 + button_state_3 + button_state_4 == BTN_PRESSED + 3 * BTN_RELEASED)||1)
    {
        send_one_packet(37);

        send_one_packet(38);

        send_one_packet(39);
    }
    else
    {
        esb_completed = true;
    }

    return NRF_SUCCESS;
}


void gpio_init( void )
{
    nrf_gpio_cfg_sense_input(BUTTON_1, NRF_GPIO_PIN_PULLUP, NRF_GPIO_PIN_SENSE_LOW);
    nrf_gpio_cfg_sense_input(BUTTON_2, NRF_GPIO_PIN_PULLUP, NRF_GPIO_PIN_SENSE_LOW);
    nrf_gpio_cfg_sense_input(BUTTON_3, NRF_GPIO_PIN_PULLUP, NRF_GPIO_PIN_SENSE_LOW);
    nrf_gpio_cfg_sense_input(BUTTON_4, NRF_GPIO_PIN_PULLUP, NRF_GPIO_PIN_SENSE_LOW);

    // Workaround for PAN_028 rev1.1 anomaly 22 - System: Issues with disable System OFF mechanism
    nrf_delay_ms(1);

    bsp_board_init(BSP_INIT_LEDS);
}

/* Converts the specified microsecond time to the closest prior RTC unit. */
static void m_convert(uint32_t time_us, uint32_t *rtc_units, uint32_t *us_units)
{
   uint32_t u1, u2, t1, t2, t3;

   t1 = time_us / 15625;
   u1 = t1 * 512;
   t2 = time_us - t1 * 15625;
   u2 = (t2 << 9) / 15625;
   t3 = (((t2 << 9) - u2 * 15625) + 256) >> 9;

   *rtc_units = u1 + u2;
   *us_units = t3;
}


void hal_timer_start(void)
{
    hal_clock_lfclk_enable();

    NVIC_ClearPendingIRQ(RTC0_IRQn);
    NVIC_EnableIRQ(RTC0_IRQn);

    NRF_RTC0->TASKS_CLEAR = 1;
    NRF_RTC0->TASKS_START = 1;
}


void hal_timer_timeout_set(uint32_t timeout_us)
{
    uint32_t rtc_units;
    uint32_t us_units;
    
    m_convert(timeout_us, &rtc_units, &us_units);
    (void)us_units;

    NRF_RTC0->CC[0]    = rtc_units;
    NRF_RTC0->EVTENSET = (RTC_EVTENSET_COMPARE0_Enabled << RTC_EVTENSET_COMPARE0_Pos);
    NRF_RTC0->INTENSET = (RTC_INTENSET_COMPARE0_Enabled << RTC_INTENSET_COMPARE0_Pos);
}


int main(void)
{
    // Initialize
 //   clocks_start();
	  hal_timer_start();
		hal_clock_hfclk_enable();
    radio_init();

    gpio_init();

    // Recover state if the device was woken from System OFF.
   // recover_state();
    // Check state of all buttons and send an esb packet with the button press if there is exactly one.
   
	  m_beacon_pdu_init(&(m_adv_pdu[0]));
    m_beacon_pdu_bd_addr_default_set(&(m_adv_pdu[0]));
	  m_beacon_pdu_data_set(&(m_adv_pdu[0])); 
	  u_crypt_aes_ccm_packet();
	
	  m_time_us = 2000; 
    while (true)
    {
			  gpio_check_and_esb_tx();
			  hal_clock_hfclk_disable();
			  m_rtc_isr_called = false;
				m_time_us += 20000;
        hal_timer_timeout_set(m_time_us);
        while ( !m_rtc_isr_called )
        {
            cpu_wfe();
        }
			  hal_clock_hfclk_enable();
				m_rtc_isr_called = false;
			  m_time_us += 1000;
        hal_timer_timeout_set(m_time_us);
        while ( !m_rtc_isr_called )
        {
            cpu_wfe();
        }
			
        // Wait for esb completed and all buttons released before going to system off.
//        if (esb_completed)
//        {
//            if (nrf_gpio_pin_read(BUTTON_1) == BTN_RELEASED &&
//                nrf_gpio_pin_read(BUTTON_2) == BTN_RELEASED &&
//                nrf_gpio_pin_read(BUTTON_3) == BTN_RELEASED &&
//                nrf_gpio_pin_read(BUTTON_4) == BTN_RELEASED
//               )
//            {
//                system_off();
//            }
//        }
    }
}
/*lint -restore */
