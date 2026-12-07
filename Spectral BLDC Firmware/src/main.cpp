#include "hw_init.h"
#include "pwm_init.h"
#include "utils.h"
#include "stm32f1xx_hal.h"
#include "adc_init.h"
#include "iodefs.h"
#include "qfplib-m3.h"
#include "SerialPacketParser.h"
#include "constants.h"
#include "motor_control.h"
#include <SPI.h>
#include "common.h"
#include "foc.h"
#include "temperature_table.h"
#include "CAN.h"
#include <Wire.h>
#include <I2C_eeprom.h>
#include "communication.h"
#include "EEPROM.h"
#include "communication_CAN.h"
#include "scope.h"
#include "cogcal.h"
#include "encal.h"
#include "offcheck.h"
#include "bootloader_config.h"
#include <IWatchdog.h>


// Define serial port
#ifdef Serial
#undef Serial // Arduino core's WSerial.h also defines Serial (as Serial2); this board uses Serialx
#endif
#define Serial Serialx
HardwareSerial Serialx(RX_COM, TX_COM); // PA3, PA2 RX,TX

// Define timer for PWM
HardwareTimer *MyTim2;
ADC_HandleTypeDef hadc1;

void setup()
{
  Bootloader_SetVectorTable();

  SPI.setMOSI(MOSI);
  SPI.setMISO(MISO);
  SPI.setSCLK(CLK);
  SPI.setClockDivider(SPI_CLOCK_DIV8); // High speed (128 / 8 = 16 MHz SPI_1 speed)

  Init_Digital_Inputs();
  Init_Digital_Outputs();

  digitalWriteFast(LED, HIGH);

  // Init system
  HAL_Init();
  SystemClock_Config();
  TM_SystemClock_Config(14); //15, Clock speed = 8*15

  // Init ADC
  MX_ADC1_Init();
  HAL_ADCEx_Calibration_Start(&hadc1);

  // Begin serial
  Serial.begin(SERIAL_SPEED);

  delay(50);

  digitalWrite(EEPROM_WP, LOW);
  Init_EEPROM();
  //Write_config();
  // Product lock: on the other product's board, read and write nothing more, drive no pin, start no control loop
  // and no hardware watchdog; stay addressable over CAN and UART so the right firmware can be flashed.
  if (Product_board_is_other())
  {
    controller.wrong_product = 1;
    controller.Error = 1;
    controller.Calibrated = 0; // it read no calibration (STEPFOC's RAM default is 1)
    Load_can_id_only();
    Setup_CAN_bus();
    return;
  }
  read_config();
  Product_stamp_at_boot();
  // Gate driver on only now, after the product check (it used to be the first thing in setup()).
  digitalWriteFast(SLEEP, HIGH);
  digitalWriteFast(RESET, HIGH);
  digitalWriteFast(EN1, HIGH);
  digitalWriteFast(EN2, HIGH);
  digitalWriteFast(EN3, HIGH);
  delay(100);

  // Begin PWM 50000 = 25Khz -> center aligned
  // PWM duty for 25khz goes from 0 - 5120 if CPU clock is 128 Mhz
  MyTim2 = pwm_high(PWM_CH1, PWM_FREQ * 2);
  MyTim2 = pwm_high(PWM_CH2, PWM_FREQ * 2);
  MyTim2 = pwm_high(PWM_CH3, PWM_FREQ * 2);
  pwm_align(MyTim2);
  Sense_zero_calibrate();

  // Get initial encoder value!
  Get_first_encoder();

  // Collect data before entering the ISR
  // This fixes velocity error
  
  for (int i = 0; i < 20; i++)
  {
    Collect_data();
    delayMicroseconds(20);
  }

  Ticker_init(TIM3, LOOP_FREQ, IT_callback);

  Setup_CAN_bus();

  // Kicked every tick from IT_callback()/Update_IT_callback_calib(), so 100ms is
  // a wide margin under normal operation but catches a real hang quickly.
  IWatchdog.begin(100000);
  Stack_paint(); // last: the free RAM painted for parameter 83 (batch 23)
}

//////////////////////////////////////////////////////////////////////////////

void loop()
{

  uint32_t ms = HAL_GetTick();
  /*
    HANDLE LED
  */
  if (controller.LED_ON_OFF == 1)
  {

    LED_status(ms);
  }

  static uint32_t last_time = 0;

  if ((ms - last_time) > 500) // run every x ms
  {
    // The angle-offset lock+sweep (Calibrate_Angle_Offset_Align) can run for tens of
    // seconds with no other serial output; let the user know it's still progressing.
    if (controller.Align_stage > 0)
    {
      Serial.print("Calibrating angle offset... stage ");
      Serial.print(controller.Align_stage);
      Serial.print("/13, sweep point ");
      Serial.println(controller.Align_point);
    }

    //Serial.print("RPM");
    //Serial.println((controller.Velocity_Filter * 60) / 16384);
    //int rpm_speed = (controller.Velocity_Filter * 60) / 16384;
    //float load_correction = PID.Iq_setpoint / (PID.Iq_setpoint - FOC.Iq);
    //float KV_value = (rpm_speed / (controller.VBUS_mV / 1000)) * load_correction;
    //Serial.print("Kv is: ");
    //Serial.println(controller.temp1);
    //Serial.print("Kv loop is: ");
    //Serial.println(KV_value);
    last_time = ms;
  }

  /*
   HANDLE CALIBRATION REPORT
  */
  Calib_report(Serial);
  /*
   UART CLI INTERFACE
  */
  UART_protocol(Serial);
  Cyclic_UART(Serial, ms);
  /*
  HANDLE CAN BUS
  */
  if (controller.CAN_init_error == 0)
  {
    CAN_protocol(Serial);
    CAN_heartbeat(ms);
    CAN_watchdog(ms);
    Scope_pump();
  }
  Encal_run();  // the encoder table on the drive, when started (also after a calibration, parameter 56)
  Cogcal_run(); // on-drive anti-cogging identification, when started
  Offcheck_run(); // the back-EMF check of the electrical offset, when started (in #Cal, parameter 98)
}
