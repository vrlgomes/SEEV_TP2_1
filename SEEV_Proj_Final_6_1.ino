/*Nome ALUNO A- AAAAAAAA AAAAAA
IPLEIRIA - Instituto Politécnico de Leiria
ESTG - Escola Superior de Tecnologia e Gestão
LEEC- Licenciatura em Engenharia Eletrotécnica e de Computadores
SEEV - Sistemas Elétricos e Eletrónicos de Veículos

TP1: Pretende-se neste trabalho prático a implementação de um algoritmo que permita criar um velocímetro,
 	 utilizando um sistema operativo de tempo real FreeRTOS. Este irá ter um Sensor de Efeito de Hall e
 	 um GPS para ler os km's percorridos e a velocidade instantânea e mostrar num LCD esses valores.

LINK: (link do código do vídeo do youtube).

*/
//Alteração: 		if (gps.hdop.isValid() && gps.hdop.hdop() < 8){

#include "Arduino.h"
#include <stdio.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_system.h"
#include "nvs_flash.h"
#include "esp_task_wdt.h"
#include "esp_freertos_hooks.h"
//**	GPS		**//
#include <TinyGPSPlus.h>
//****************//
//**	LCD		**//
#include <Adafruit_GFX.h>    	// Core graphics library
#include <Adafruit_ST7789.h> 	// Hardware-specific library for ST7789
#include <SPI.h>
//****************//
/*-------------------------------------------------------------------------*/
//**	GPS		**//
//#define RXD2 16
//#define TXD2 17
//HardwareSerial neogps(1);
//**	LED PWM		**//
// the number of the LED pin
#define LEDPinR			32
#define LEDPinG			33
#define LEDPinB			26
#define LedPinESP32		5
// Setting PWM frequency, channels and bit resolution
#define FREQ			5000
#define REDChannel		0
#define GREENChannel	1
#define BLUEChannel		2
// Bit resolution 2^8 = 256
#define resolution		8
//********************//
//**	Buttons	**//
// pin to generate interrupts
#define BUTTON_1	27
#define BUTTON_2	14
#define BUTTON_3	12
#define BUTTON_4	13
#define uxMaxCount 	1
//****************//
//**	LCD		**//
#define TFT_CS 			-1
#define TFT_RST 		4 // Or set to -1 and connect to Arduino RESET pin
#define TFT_DC 			2
#define SerialDebugging true
//****************//
//**	Hall Sensor		**//
#define SNSR_PIN_D0  	25
#define AR_PIN_A0	  	36
//************************//
//**	Battery		**//
#define ADC_RESOLUTION 	10
#define LedPinESP32		5
//**	*******		**//
/*-------------------------------------------------------------------------*/
/* The tasks to be created. */
static void vTask_B1( void *pvParameters );
static void vTask_B2( void *pvParameters );
static void vTask_B3( void *pvParameters );
static void vTask_B4( void *pvParameters );

static void vTask_GPS_init( void *pvParameters );
static void vTask_GPS_Runner82( void *pvParameters );
static void vTask_HallSensor_PulseCount( void *pvParameters );

static void vTask_LCD( void *pvParameters );
static void vTask_GPS( void *pvParameters );
static void vTask_HallSensor( void *pvParameters );
static void vTask_StopWatch( void *pvParameters );
static void vTask_LEDs( void *pvParameters );

/* The service routine for the interrupt.  This is the interrupt that the task
will be synchronized with. */
static void IRAM_ATTR vButton_1_INT( void );
static void IRAM_ATTR vButton_2_INT( void );
static void IRAM_ATTR vButton_3_INT( void );
static void IRAM_ATTR vButton_4_INT( void );

static void IRAM_ATTR vHallSensor_INT( void );
/*-------------------------------------------------------------------------*/
/* Used to hold the handle of Task's. */
TaskHandle_t xTask_B1_Handle;
TaskHandle_t xTask_B2_Handle;
TaskHandle_t xTask_B3_Handle;
TaskHandle_t xTask_B4_Handle;

TaskHandle_t xTask_GPS_init_Handle;
TaskHandle_t xTask_GPSRunner82_Handle;
TaskHandle_t xTask_HS_PC_Handle;

TaskHandle_t xTask_LCD_Handle;
TaskHandle_t xTask_GPS_Handle;
TaskHandle_t xTask_HS_Handle;
TaskHandle_t xTask_SW_Handle;
TaskHandle_t xTask_LEDs_Handle;

/* Declare a variable of type QueueHandle_t.  This is used to store the queue
that is accessed by received task and sender tasks. */
QueueHandle_t	xQueue_LEDs;
QueueHandle_t	xQueue_Dados_GPS;
QueueHandle_t	xQueue_Dados_HS;
QueueHandle_t	xQueue_Dados_SW;

/* Declare a variable of type SemaphoreHandle_t.  This is used to reference the
semaphore that is used to synchronize a task with an interrupt. */
SemaphoreHandle_t xCountingSemaphore_B1;
SemaphoreHandle_t xCountingSemaphore_B2;
SemaphoreHandle_t xCountingSemaphore_B3;
SemaphoreHandle_t xCountingSemaphore_B4;

SemaphoreHandle_t xBinarySemaphore_HS_PC;

/* Declare a variable of type SemaphoreHandle_t.  This is used to reference the
mutex type semaphore that is used to ensure mutual exclusive access to stdout. */
SemaphoreHandle_t xMutex;

/* Declare a variable of type SemaphoreHandle_t.  This is used to reference the
semaphore that is used to synchronize a task with an interrupt. */
//SemaphoreHandle_t xBinarySemaphore_HS;
/*inicial*/
UBaseType_t uxPriority_B1		= 1;
UBaseType_t uxPriority_B2		= 1;
UBaseType_t uxPriority_B3		= 1;
UBaseType_t uxPriority_B4		= 1;

UBaseType_t uxPriority_GPS_init	= 4;
UBaseType_t uxPriority_GPSRunner= 2;
UBaseType_t uxPriority_HS_PC	= 1;

UBaseType_t uxPriority_LCD		= 1;
UBaseType_t uxPriority_GPS		= 1;
UBaseType_t uxPriority_HS		= 1;
UBaseType_t uxPriority_SW		= 1;
UBaseType_t uxPriority_LEDs		= 1;

/*em funcionamento*/
//			uxPriority_B1		= 3;
//			uxPriority_B2		= 2;
//			uxPriority_B3		= 3;
//			uxPriority_B4		= 1;

//			uxPriority_GPS_init	= 0;
//			uxPriority_GPSRunner= 2;
//			uxPriority_HS_PC	= 4;

//			uxPriority_LCD		= 4;
//			uxPriority_GPS		= 2;
//			uxPriority_HS		= 3;
//			uxPriority_SW		= 3;
//			uxPriority_LEDs		= 1;
/*-------------------------------------------------------------------------*/

//**	variaveis globais	**//
volatile int	page = -1;					//variavel global para definir a pagina a mostrar

volatile float	def_size = 25;				//tamanho da roda ('')

volatile bool	display_ON_OFF	= true;		//ON = True / OFF = False
volatile bool	dark_mode		= true;

volatile bool 	running		= false,		//variaveis globais para definir cronometro
				start		= false,
				reset		= false;
volatile bool 	reset_GPS	= false,
				reset_HS	= false;

volatile unsigned long 	pulseCount 	= 0,	//variaveis globais Sensor de Efeito de Hall
						kmCount		= 0;
//**	*****************	**//
/********GPS********/
/*
   This sample code demonstrates just about every built-in operation of TinyGPSPlus (TinyGPSPlus).
   It requires the use of SoftwareSerial, and assumes that you have a
   9600-baud serial GPS device hooked up on pins 16(rx) and 17(tx).
*/
static const int RXPin = 16, TXPin = 17;
//static const uint32_t GPSBaud = 4800;
// The TinyGPSPlus object
TinyGPSPlus gps;
// The serial connection to the GPS device
HardwareSerial neogps(1);
/*******************/
/********LCD********/
Adafruit_ST7789 tft = Adafruit_ST7789(TFT_CS, TFT_DC, TFT_RST);
/*******************/
/*-------------------------------------------------------------------------*/
//** typedef struct's	**//
typedef struct {	//xStopWatch
	int		hour		= 0,
			minute		= 0,
			second		= 0,
			hour_odo	= 0,
			minute_odo	= 0,
			second_odo	= 0;
} xStopWatch;
//typedef struct {	//xStopWatch_Data
//	TickType_t	elapsed_Time	= 0,
//				elapsed_Time_odo= 0;
//} xStopWatch_Data;

typedef struct {	//xHallSensor
	float	velc	= 0,
			km		= 0,
			km_odo	= 0;
} xHallSensor;

typedef struct {	//xGPS
	float	velc	= 0,
			km		= 0,
			km_odo	= 0;
	int	day,
		month,
		hour,
		minute,
		satellite;

	uint32_t satellites = 0;
	char course[3]="N ";

} xGPS;

typedef struct {	//xLEDs_DutyCycle
	int 	dutyCycle_RED	=	0,
			dutyCycle_BLUE	=	pow(2,resolution),
			dutyCycle_GREEN	=	0;
} xLEDs_DutyCycle;
//************************//
/*-------------------------------------------------------------------------*/
//**	my_vApplicationIdleHook	**//
/* A variable that is incremented by the idle task hook function. */
volatile unsigned long ulIdleCycleCount = 0UL;
//**							**//
/*-------------------------------------------------------------------------*/

//The setup function is called once at startup of the sketch
void setup( void )
{
// Add your initialization code here

	// Set loopTask max priority before deletion
	vTaskPrioritySet(NULL, configMAX_PRIORITIES-1);

	// Init USART and set Baud-rate to 115200
	Serial.begin(115200);

	//Begin serial communication Neo6mGPS
	neogps.begin(9600, SERIAL_8N1, RXPin, TXPin);

	// Inicializar o tft
    tft.init(240, 240, 3);           // Init ST7789 240x240		//SPI_MODE_3
	tft.setRotation(3);
    tft.fillScreen(ST77XX_BLACK);
	Serial.println("fillScreen");

	esp_register_freertos_idle_hook (my_vApplicationIdleHook);

	pinMode(BUTTON_1, INPUT_PULLUP); //INPUT_PULLUP para botao boot
	attachInterrupt(digitalPinToInterrupt(BUTTON_1), &vButton_1_INT, FALLING);
	pinMode(BUTTON_2, INPUT_PULLUP); //INPUT_PULLUP para botao boot
	attachInterrupt(digitalPinToInterrupt(BUTTON_2), &vButton_2_INT, FALLING);
	pinMode(BUTTON_3, INPUT_PULLUP); //INPUT_PULLUP para botao boot
	attachInterrupt(digitalPinToInterrupt(BUTTON_3), &vButton_3_INT, FALLING);
	pinMode(BUTTON_4, INPUT_PULLUP); //INPUT_PULLUP para botao boot
	attachInterrupt(digitalPinToInterrupt(BUTTON_4), &vButton_4_INT, FALLING);

	//**	HS		**//
	pinMode(SNSR_PIN_D0, INPUT_PULLUP); //INPUT_PULLUP para sensor D0
	attachInterrupt(digitalPinToInterrupt(SNSR_PIN_D0), &vHallSensor_INT, FALLING);
	//****************//
	//**	Battery		**//
	analogReadResolution(ADC_RESOLUTION);
	//**	*******		**//
	/* Before a semaphore is used it must be explicitly created.  In this example
  	a counting semaphore is created.  The semaphore is created to have a maximum
    count value of 10, and an initial count value of 0. */
	xCountingSemaphore_B1 = xSemaphoreCreateCounting( uxMaxCount, 0 );
	xCountingSemaphore_B2 = xSemaphoreCreateCounting( uxMaxCount, 0 );
	xCountingSemaphore_B3 = xSemaphoreCreateCounting( uxMaxCount, 0);
	xCountingSemaphore_B4 = xSemaphoreCreateCounting( uxMaxCount, 0 );

    /* Before a semaphore is used it must be explicitly created.  In this example
    a binary semaphore is created. */
//	vSemaphoreCreateBinary( xBinarySemaphore_HS );
	vSemaphoreCreateBinary(xBinarySemaphore_HS_PC);

	/* The queue is created to hold a maximum of 3 (1->xQueue_Time) structures of type xData. */
	xQueue_Dados_GPS		= xQueueCreate( 5, sizeof( xGPS ) );
	xQueue_Dados_HS			= xQueueCreate( 5, sizeof( xHallSensor ) );
	xQueue_Dados_SW			= xQueueCreate( 5, sizeof( xStopWatch ) );
	xQueue_LEDs				= xQueueCreate( 5, sizeof( xLEDs_DutyCycle ) );

	/* Before a semaphore is used it must be explicitly created.*/
	xMutex 	   = xSemaphoreCreateMutex();

	/* Check the semaphore/queue/mutex were created successfully. */
	if(	   xMutex				 != NULL

		&& xCountingSemaphore_B1 != NULL
		&& xCountingSemaphore_B2 != NULL
		&& xCountingSemaphore_B3 != NULL
		&& xCountingSemaphore_B4 != NULL

		&& xBinarySemaphore_HS_PC!= NULL

		&& xQueue_Dados_GPS 	 != NULL
		&& xQueue_Dados_HS 		 != NULL
		&& xQueue_Dados_SW 		 != NULL
		&& xQueue_LEDs			 != NULL
	){
		/* Create the 'Button 1' task.  This is the task that will be synchronized
		with the interrupt.  The Button 1 task is created with a high priority to
		ensure it runs immediately after the interrupt exits.  In this case a
		priority of 3 is chosen. */
		xTaskCreatePinnedToCore( vTask_B1, "Button 1", 1024, NULL, uxPriority_B1, &xTask_B1_Handle, 1);
		Serial.println("Create Button 1");

		/* Create the 'Button 2' task.  This is the task that will be synchronized
		with the interrupt.  The Button 2 task is created with a high priority to
		ensure it runs immediately after the interrupt exits.  In this case a
		priority of 2 is chosen. */
		xTaskCreatePinnedToCore( vTask_B2, "Button 2", 1024, NULL, uxPriority_B2, &xTask_B2_Handle, 1);
		Serial.println("Create Button 2");

		/* Create the 'Button 3' task.  This is the task that will be synchronized
		with the interrupt.  The Button 3 task is created with a high priority to
		ensure it runs immediately after the interrupt exits.  In this case a
		priority of 3 is chosen. */
		xTaskCreatePinnedToCore( vTask_B3, "Button 3", 1024, NULL, uxPriority_B3, &xTask_B3_Handle, 1);
		Serial.println("Create Button 3");

		/* Create the 'Button 4' task.  This is the task that will be synchronized
		with the interrupt.  The Button 4 task is created with a high priority to
		ensure it runs immediately after the interrupt exits.  In this case a
		priority of 1 is chosen. */
		xTaskCreatePinnedToCore( vTask_B4, "Button 4", 1024, NULL, uxPriority_B4, &xTask_B4_Handle, 1);
		Serial.println("Create Button 4");

		xTaskCreatePinnedToCore( vTask_GPS_init, 			"Task GPS_init", 	 2048, NULL, uxPriority_GPS_init,&xTask_GPS_init_Handle,  1);
		xTaskCreatePinnedToCore( vTask_LCD, 				"Task LCD", 		 4096, NULL, uxPriority_LCD,  	 &xTask_LCD_Handle, 	  1);
		xTaskCreatePinnedToCore( vTask_GPS,		 			"Task GPS",	 		 2048, NULL, uxPriority_GPS, 	 &xTask_GPS_Handle, 	  1);
		xTaskCreatePinnedToCore( vTask_HallSensor,			"Task HallSensor",	 2048, NULL, uxPriority_HS, 	 &xTask_HS_Handle, 		  1);
		xTaskCreatePinnedToCore( vTask_StopWatch,			"Task StopWatch",	 2048, NULL, uxPriority_SW, 	 &xTask_SW_Handle, 		  1);
		xTaskCreatePinnedToCore( vTask_LEDs, 	 			"Task LED's", 		 2048, NULL, uxPriority_LEDs,	 &xTask_LEDs_Handle, 	  1);

		xTaskCreatePinnedToCore( vTask_GPS_Runner82,		"Task GPS_Runner82", 2048, NULL,uxPriority_GPSRunner,&xTask_GPSRunner82_Handle,1);
		xTaskCreatePinnedToCore(vTask_HallSensor_PulseCount,"Task HS_PulseCount",2048, NULL, uxPriority_HS_PC,	 &xTask_HS_PC_Handle,	   1);

		Serial.println( "vTask_GPS_init, vTask_LCD, vTask_GPS, vTask_HallSensor, vTask_StopWatch, "
						"vTask_LEDs, vTask_GPS_Runner82, vTask_HallSensor_PulseCount");

		/*	Suspender todas as task's	*/
		vTaskSuspend(xTask_B1_Handle);
		vTaskSuspend(xTask_B2_Handle);
		vTaskSuspend(xTask_B3_Handle);
//		vTaskSuspend(xTask_B4_Handle);
		vTaskSuspend(xTask_GPS_Handle);
		vTaskSuspend(xTask_HS_Handle);
		vTaskSuspend(xTask_SW_Handle);
		vTaskSuspend(xTask_LEDs_Handle);
		vTaskSuspend(xTask_LCD_Handle);
		vTaskSuspend(xTask_HS_PC_Handle);
		/*								*/
		Serial.println("vTaskSuspend");
	}
	else
	{
		/* The queue could not be created. */
		Serial.println("The CountingSemaphore/Queue/Mutex could not be created.");
	}
	Serial.flush();
	/* If all is well we will never reach here as the scheduler will now be
    running the tasks.  If we do reach here then it is likely that there was
    insufficient heap memory available for a resource to be created. */
//  for( ;; );
//  return 0;
}
/*-----------------------------------------------------------*/
static void IRAM_ATTR vButton_1_INT( void )
{
	static portBASE_TYPE xHigherPriorityTaskWoken;

	xHigherPriorityTaskWoken = pdFALSE;

	/* 'Give' the semaphore multiple times.  The first will unblock the handler
  	task, the following 'gives' are to demonstrate that the semaphore latches
  	the events to allow the handler task to process them in turn without any
  	events getting lost.  This simulates multiple interrupts being taken by the
	processor, even though in this case the events are simulated within a single
	interrupt occurrence.*/
	xSemaphoreGiveFromISR( xCountingSemaphore_B1, (BaseType_t*)&xHigherPriorityTaskWoken );

	if( xHigherPriorityTaskWoken == pdTRUE )
	{
		/* Giving the semaphore unblocked a task, and the priority of the
    	unblocked task is higher than the currently running task - force
    	a context switch to ensure that the interrupt returns directly to
    	the unblocked (higher priority) task.

    	NOTE: The syntax for forcing a context switch is different depending
    	on the port being used.  Refer to the examples for the port you are
    	using for the correct method to use! */
		portYIELD_FROM_ISR();
		//vPortYield();
	}
}
static void IRAM_ATTR vButton_2_INT( void )
{
	static portBASE_TYPE xHigherPriorityTaskWoken;

	xHigherPriorityTaskWoken = pdFALSE;

	/* 'Give' the semaphore multiple times.  The first will unblock the handler
  	task, the following 'gives' are to demonstrate that the semaphore latches
  	the events to allow the handler task to process them in turn without any
  	events getting lost.  This simulates multiple interrupts being taken by the
	processor, even though in this case the events are simulated within a single
	interrupt occurrence.*/
	xSemaphoreGiveFromISR( xCountingSemaphore_B2, (BaseType_t*)&xHigherPriorityTaskWoken );

	if( xHigherPriorityTaskWoken == pdTRUE )
	{
		/* Giving the semaphore unblocked a task, and the priority of the
    	unblocked task is higher than the currently running task - force
    	a context switch to ensure that the interrupt returns directly to
    	the unblocked (higher priority) task.

    	NOTE: The syntax for forcing a context switch is different depending
    	on the port being used.  Refer to the examples for the port you are
    	using for the correct method to use! */
		portYIELD_FROM_ISR();
		//vPortYield();
	}
}
static void IRAM_ATTR vButton_3_INT( void )
{
	static portBASE_TYPE xHigherPriorityTaskWoken;

	xHigherPriorityTaskWoken = pdFALSE;

	/* 'Give' the semaphore multiple times.  The first will unblock the handler
  	task, the following 'gives' are to demonstrate that the semaphore latches
  	the events to allow the handler task to process them in turn without any
  	events getting lost.  This simulates multiple interrupts being taken by the
	processor, even though in this case the events are simulated within a single
	interrupt occurrence.*/
	xSemaphoreGiveFromISR( xCountingSemaphore_B3, (BaseType_t*)&xHigherPriorityTaskWoken );

	if( xHigherPriorityTaskWoken == pdTRUE )
	{
		/* Giving the semaphore unblocked a task, and the priority of the
    	unblocked task is higher than the currently running task - force
    	a context switch to ensure that the interrupt returns directly to
    	the unblocked (higher priority) task.

    	NOTE: The syntax for forcing a context switch is different depending
    	on the port being used.  Refer to the examples for the port you are
    	using for the correct method to use! */
		portYIELD_FROM_ISR();
		//vPortYield();
	}
}
static void IRAM_ATTR vButton_4_INT( void )
{
	static portBASE_TYPE xHigherPriorityTaskWoken;

	xHigherPriorityTaskWoken = pdFALSE;

	/* 'Give' the semaphore multiple times.  The first will unblock the handler
  	task, the following 'gives' are to demonstrate that the semaphore latches
  	the events to allow the handler task to process them in turn without any
  	events getting lost.  This simulates multiple interrupts being taken by the
	processor, even though in this case the events are simulated within a single
	interrupt occurrence.*/
	xSemaphoreGiveFromISR( xCountingSemaphore_B4, (BaseType_t*)&xHigherPriorityTaskWoken );

	if( xHigherPriorityTaskWoken == pdTRUE )
	{
		/* Giving the semaphore unblocked a task, and the priority of the
    	unblocked task is higher than the currently running task - force
    	a context switch to ensure that the interrupt returns directly to
    	the unblocked (higher priority) task.

    	NOTE: The syntax for forcing a context switch is different depending
    	on the port being used.  Refer to the examples for the port you are
    	using for the correct method to use! */
		portYIELD_FROM_ISR();
		//vPortYield();
	}
}

static void IRAM_ATTR vHallSensor_INT( void )
{
	static portBASE_TYPE xHigherPriorityTaskWoken;

	xHigherPriorityTaskWoken = pdFALSE;

	/* 'Give' the semaphore multiple times.  The first will unblock the handler
  	task, the following 'gives' are to demonstrate that the semaphore latches
  	the events to allow the handler task to process them in turn without any
  	events getting lost.  This simulates multiple interrupts being taken by the
	processor, even though in this case the events are simulated within a single
	interrupt occurrence.*/
	xSemaphoreGiveFromISR( xBinarySemaphore_HS_PC, (BaseType_t*)&xHigherPriorityTaskWoken );

	if( xHigherPriorityTaskWoken == pdTRUE )
	{
		/* Giving the semaphore unblocked a task, and the priority of the
    	unblocked task is higher than the currently running task - force
    	a context switch to ensure that the interrupt returns directly to
    	the unblocked (higher priority) task.

    	NOTE: The syntax for forcing a context switch is different depending
    	on the port being used.  Refer to the examples for the port you are
    	using for the correct method to use! */
		portYIELD_FROM_ISR();
		//vPortYield();
	}
}
/*-----------------------------------------------------------*/

static void vTask_B1( void *pvParameters )
{
	TickType_t xLastWakeTime;
	const TickType_t xTicksToWait = 100 / portTICK_PERIOD_MS;
	portBASE_TYPE xStatus;

	//**	LCD	**//
	uint16_t	Display_Backround_Color = 	ST77XX_BLACK;
	uint16_t	Display_Text_Color 		=	ST77XX_CYAN;
	//**	**//

	int count = 0;

	/* The xLastWakeTime variable needs to be initialized with the current tick
	 count.  Note that this is the only time we access this variable.  From this
	 point on xLastWakeTime is managed automatically by the vTaskDelayUntil()
	 API function. */
	xLastWakeTime = xTaskGetTickCount();

	/* Note that when you create a binary semaphore in FreeRTOS, it is ready
	  to be taken, so you may want to take the semaphore after you create it
	  so that the task waiting on this semaphore will block until given by
	  another task. */
	xSemaphoreTake( xCountingSemaphore_B1, 0);
	uxPriority_B1 = uxTaskPriorityGet(NULL);
	Serial.print("vTask_B1		Priority: ");				Serial.println(uxPriority_B1);

	/* As per most tasks, this task is implemented within an infinite loop. */
	for( ;; )
	{
		uxPriority_B1 = uxTaskPriorityGet(NULL);
		Serial.print("vTask_B1	for( ;; )	Priority: ");	Serial.println(uxPriority_B1);

		/* Use the semaphore to wait for the event.  The semaphore was created
    	before the scheduler was started so before this task ran for the first
    	time.  The task blocks indefinitely meaning this function call will only
    	return once the semaphore has been successfully obtained - so there is no
    	need to check the returned value. */
		xSemaphoreTake( xCountingSemaphore_B1, portMAX_DELAY );
//		Serial.println("vTask_B1	xSemaphoreTake  B1  ");
		detachInterrupt(digitalPinToInterrupt(BUTTON_1));
		vTaskDelay(xTicksToWait/10);
		attachInterrupt(digitalPinToInterrupt(BUTTON_1), &vButton_1_INT, FALLING);
		Serial.println("vTask_B1	B1 detachInterrupt  vTaskDelay  attachInterrupt B1");

		if (page == 3){							//pag 4 def modo escuro
			Serial.print("vTask_B1	page: ");
			Serial.println(page);

			dark_mode = !dark_mode;
			Serial.print("vTask_B1	dark_mode: ");
			Serial.println(dark_mode);
			if (dark_mode){
				Display_Backround_Color = 	ST77XX_BLACK;
			}
			else{
				Display_Backround_Color = 	ST77XX_WHITE;
			}
			tft.fillScreen(Display_Backround_Color);
			//Desenhar base dos Botoes
			tft.fillRoundRect(207, 0, 33, 129, 10, ST77XX_BLUE);		//fillRoundRect(int16_t x0, int16_t y0, int16_t w, int16_t h, int16_t radius, uint16_t color);
			vTaskDelay(xTicksToWait/10);

		}
		else{				//pag4 modo escuro
			Serial.print("vTask_B1	page: ");
			Serial.println(page);
			display_ON_OFF = !display_ON_OFF;
			Serial.print("vTask_B1	display_ON_OFF: ");
			Serial.println(display_ON_OFF);
			vTaskDelay(xTicksToWait*5);
			xSemaphoreTake(xMutex, portMAX_DELAY);
			{
				tft.enableDisplay(display_ON_OFF);				// apply
				vTaskDelay(xTicksToWait/10);
			}
			xSemaphoreGive(xMutex);
		}

		if (!display_ON_OFF){							//ecra desligado suspende tarefas e cronometro
			Serial.print("vTask_LCD	display_ON_OFF: ");		Serial.println(display_ON_OFF);
			xSemaphoreTake(xMutex, portMAX_DELAY);
			{
				running = false;
				start	= false;
				vTaskDelay(xTicksToWait/10);
				vTaskSuspend(xTask_B2_Handle);
				vTaskSuspend(xTask_B3_Handle);
				vTaskSuspend(xTask_B4_Handle);

				vTaskSuspend(xTask_GPS_Handle);
				vTaskSuspend(xTask_HS_Handle);
				vTaskSuspend(xTask_SW_Handle);
				vTaskSuspend(xTask_LEDs_Handle);
				vTaskSuspend(xTask_LCD_Handle);
				vTaskSuspend(xTask_HS_PC_Handle);
			}
			xSemaphoreGive(xMutex);
			vTaskDelay(xTicksToWait/10);
			Serial.print("vTask_LCD	running: ");	Serial.println(running);
			Serial.print("vTask_LCD	start: ");		Serial.println(start);
			Serial.println("vTask_LCD	vTaskSuspend");
		}
		else{
			vTaskResume(xTask_B2_Handle);
			vTaskResume(xTask_B3_Handle);
			vTaskResume(xTask_B4_Handle);

			vTaskResume(xTask_GPS_Handle);
			vTaskResume(xTask_HS_Handle);
			vTaskResume(xTask_SW_Handle);
			vTaskResume(xTask_LEDs_Handle);
			vTaskResume(xTask_LCD_Handle);
			vTaskResume(xTask_HS_PC_Handle);
			vTaskDelay(xTicksToWait/10);
			Serial.println("vTask_LCD	vTaskResume");
		}
		count++;
		/* To get here the event must have occurred.  Process the event (in this
    	case we just print out a message). */
		Serial.print( "vTask_B1\tcount:" );		Serial.println(count);
		Serial.flush();
		/* We want this task to execute exactly every 250 milliseconds.  As per
		 the vTaskDelay() function, time is measured in ticks, and the
		 portTICK_PERIOD_MS constant is used to convert this to milliseconds.
		 xLastWakeTime is automatically updated within vTaskDelayUntil() so does not
		 have to be updated by this task code. */
//		vTaskDelayUntil(&xLastWakeTime, xTicksToWait);
	}
}
static void vTask_B2( void *pvParameters )
{
	TickType_t xLastWakeTime;
	const TickType_t xTicksToWait = 100 / portTICK_PERIOD_MS;
	portBASE_TYPE xStatus;

	int count = 0;

	/* The xLastWakeTime variable needs to be initialized with the current tick
	 count.  Note that this is the only time we access this variable.  From this
	 point on xLastWakeTime is managed automatically by the vTaskDelayUntil()
	 API function. */
	xLastWakeTime = xTaskGetTickCount();

	/* Note that when you create a binary semaphore in FreeRTOS, it is ready
	  to be taken, so you may want to take the semaphore after you create it
	  so that the task waiting on this semaphore will block until given by
	  another task. */
	xSemaphoreTake( xCountingSemaphore_B2, 0);
	uxPriority_B2 = uxTaskPriorityGet(NULL);

	Serial.print("vTask_B2		Priority: ");				Serial.println(uxPriority_B2);

	/* As per most tasks, this task is implemented within an infinite loop. */
	for( ;; )
	{
		uxPriority_B2 = uxTaskPriorityGet(NULL);
		Serial.print("vTask_B2	for( ;; )	Priority: ");	Serial.println(uxPriority_B2);

		/* Use the semaphore to wait for the event.  The semaphore was created
    	before the scheduler was started so before this task ran for the first
    	time.  The task blocks indefinitely meaning this function call will only
    	return once the semaphore has been successfully obtained - so there is no
    	need to check the returned value. */
		xSemaphoreTake( xCountingSemaphore_B2, portMAX_DELAY );
//		Serial.println("vTask_B2	xSemaphoreTake  B2  ");
		detachInterrupt(digitalPinToInterrupt(BUTTON_2));
		vTaskDelay(xTicksToWait/10);
		attachInterrupt(digitalPinToInterrupt(BUTTON_2), &vButton_2_INT, FALLING);
		Serial.println("vTask_B2	B2 detachInterrupt  vTaskDelay  attachInterrupt B2");

		if(page == 3){
			Serial.print("vTask_B2	page: ");			Serial.println(page);
			def_size += 0.5;
			vTaskDelay(xTicksToWait/10);

			if (def_size > 35){
				def_size = 35;
				vTaskDelay(xTicksToWait/10);
			}
			Serial.print("vTask_B2	def_size: ");		Serial.println(def_size);
		}
		else{					//botao UP
			Serial.print("vTask_B2	page: ");			Serial.println(page);

			start = !start;
			vTaskDelay(xTicksToWait/10);
			Serial.print("vTask_B2	start: ");			Serial.println(start);
		}

		count++;
		/* To get here the event must have occurred.  Process the event (in this
    	case we just print out a message). */
		Serial.print( "vTask_B2\tcount:" );		Serial.println(count);
		Serial.flush();
		/* We want this task to execute exactly every 250 milliseconds.  As per
		 the vTaskDelay() function, time is measured in ticks, and the
		 portTICK_PERIOD_MS constant is used to convert this to milliseconds.
		 xLastWakeTime is automatically updated within vTaskDelayUntil() so does not
		 have to be updated by this task code. */
//		vTaskDelayUntil(&xLastWakeTime, xTicksToWait);
	}
}
static void vTask_B3( void *pvParameters )
{
	TickType_t xLastWakeTime;
	const TickType_t xTicksToWait = 100 / portTICK_PERIOD_MS;
	portBASE_TYPE xStatus;

	int count = 0;

	/* The xLastWakeTime variable needs to be initialized with the current tick
	 count.  Note that this is the only time we access this variable.  From this
	 point on xLastWakeTime is managed automatically by the vTaskDelayUntil()
	 API function. */
	xLastWakeTime = xTaskGetTickCount();

	/* Note that when you create a binary semaphore in FreeRTOS, it is ready
	  to be taken, so you may want to take the semaphore after you create it
	  so that the task waiting on this semaphore will block until given by
	  another task. */
	xSemaphoreTake( xCountingSemaphore_B3, 0);
	uxPriority_B3 = uxTaskPriorityGet(NULL);

	Serial.print("vTask_B3		Priority: ");				Serial.println(uxPriority_B3);

	/* As per most tasks, this task is implemented within an infinite loop. */
	for( ;; )
	{
		uxPriority_B3 = uxTaskPriorityGet(NULL);
		Serial.print("vTask_B3	for( ;; )	Priority: ");	Serial.println(uxPriority_B3);

		/* Use the semaphore to wait for the event.  The semaphore was created
    	before the scheduler was started so before this task ran for the first
    	time.  The task blocks indefinitely meaning this function call will only
    	return once the semaphore has been successfully obtained - so there is no
    	need to check the returned value. */
		xSemaphoreTake( xCountingSemaphore_B3, portMAX_DELAY );
//		Serial.println("vTask_B3	xSemaphoreTake  B3  ");
		detachInterrupt(digitalPinToInterrupt(BUTTON_3));
		vTaskDelay(xTicksToWait/10);
		attachInterrupt(digitalPinToInterrupt(BUTTON_3), &vButton_3_INT, FALLING);
		Serial.println("vTask_B3	B3 detachInterrupt  vTaskDelay  attachInterrupt B3");

		if(page == 3){				//botao DOWN
			Serial.print("vTask_B3	page: ");		Serial.println(page);
			def_size -= 0.5;
			vTaskDelay(xTicksToWait/10);
			if (def_size < 15){
				def_size = 15;
				vTaskDelay(xTicksToWait/10);
			}
			Serial.print("vTask_B3	def_size: ");	Serial.println(def_size);
		}
		else{
			Serial.print("vTask_B3	page: ");			Serial.println(page);

			reset 		= true;
			reset_GPS	= true;
			reset_HS	= true;
			vTaskDelay(xTicksToWait/10);

			Serial.print("vTask_B3	reset: ");			Serial.println(reset);
			Serial.print("vTask_B3	reset_GPS: ");		Serial.println(reset_GPS);
			Serial.print("vTask_B3	reset_HS: ");		Serial.println(reset_HS);

			uxPriority_GPS		= 4;
			uxPriority_HS		= 4;
			uxPriority_SW		= 4;
			vTaskDelay(xTicksToWait/10);

			vTaskPrioritySet( xTask_GPS_Handle,	uxPriority_GPS);
			vTaskPrioritySet( xTask_HS_Handle,	uxPriority_HS);
			vTaskPrioritySet( xTask_SW_Handle,	uxPriority_SW);
			vTaskDelay(xTicksToWait/10);
		}

		count++;
		/* To get here the event must have occurred.  Process the event (in this
    	case we just print out a message). */
		Serial.print( "vTask_B3\tcount:" );		Serial.println(count);
		Serial.flush();
		/* We want this task to execute exactly every 250 milliseconds.  As per
		 the vTaskDelay() function, time is measured in ticks, and the
		 portTICK_PERIOD_MS constant is used to convert this to milliseconds.
		 xLastWakeTime is automatically updated within vTaskDelayUntil() so does not
		 have to be updated by this task code. */
//		vTaskDelayUntil(&xLastWakeTime, xTicksToWait);
	}
}
static void vTask_B4( void *pvParameters )
{
	TickType_t xLastWakeTime;
	const TickType_t xTicksToWait = 100 / portTICK_PERIOD_MS;
	portBASE_TYPE xStatus;

	int count = 0;

	/* The xLastWakeTime variable needs to be initialized with the current tick
	 count.  Note that this is the only time we access this variable.  From this
	 point on xLastWakeTime is managed automatically by the vTaskDelayUntil()
	 API function. */
	xLastWakeTime = xTaskGetTickCount();

	/* Note that when you create a binary semaphore in FreeRTOS, it is ready
	  to be taken, so you may want to take the semaphore after you create it
	  so that the task waiting on this semaphore will block until given by
	  another task. */
	xSemaphoreTake( xCountingSemaphore_B4, 0);
	uxPriority_B4 = uxTaskPriorityGet(NULL);
	Serial.print("vTask_B4		Priority: ");				Serial.println(uxPriority_B4);

	/* As per most tasks, this task is implemented within an infinite loop. */
	for( ;; )
	{
		uxPriority_B4 = uxTaskPriorityGet(NULL);
		Serial.print("vTask_B4	for( ;; )	Priority: ");	Serial.println(uxPriority_B4);

		/* Use the semaphore to wait for the event.  The semaphore was created
    	before the scheduler was started so before this task ran for the first
    	time.  The task blocks indefinitely meaning this function call will only
    	return once the semaphore has been successfully obtained - so there is no
    	need to check the returned value. */
		xSemaphoreTake( xCountingSemaphore_B4, portMAX_DELAY );
//		Serial.println("vTask_B4	xSemaphoreTake  B4  ");
		detachInterrupt(digitalPinToInterrupt(BUTTON_4));
		vTaskDelay(xTicksToWait/10);
		attachInterrupt(digitalPinToInterrupt(BUTTON_4), &vButton_4_INT, FALLING);
		Serial.println("vTask_B4	B4 detachInterrupt  vTaskDelay  attachInterrupt B4");

		page++;
		vTaskDelay(xTicksToWait/10);

		if (page > 3){
			page = 0;
			vTaskDelay(xTicksToWait/10);
		}
		Serial.print("vTask_B4	Pagina: ");	Serial.println(page);

		count++;
		/* To get here the event must have occurred.  Process the event (in this
    	case we just print out a message). */
		Serial.print( "vTask_B4\tcount:" );		Serial.println(count);
		Serial.flush();
		/* We want this task to execute exactly every 250 milliseconds.  As per
		 the vTaskDelay() function, time is measured in ticks, and the
		 portTICK_PERIOD_MS constant is used to convert this to milliseconds.
		 xLastWakeTime is automatically updated within vTaskDelayUntil() so does not
		 have to be updated by this task code. */
//		vTaskDelayUntil(&xLastWakeTime, xTicksToWait);
	}
}

static void vTask_HallSensor_PulseCount( void *pvParameters )
{
	TickType_t xLastWakeTime;
	const TickType_t xTicksToWait = 100 / portTICK_PERIOD_MS;
	portBASE_TYPE xStatus;

	int count = 0;

	/* The xLastWakeTime variable needs to be initialized with the current tick
	 count.  Note that this is the only time we access this variable.  From this
	 point on xLastWakeTime is managed automatically by the vTaskDelayUntil()
	 API function. */
	xLastWakeTime = xTaskGetTickCount();

	/* Note that when you create a binary semaphore in FreeRTOS, it is ready
	  to be taken, so you may want to take the semaphore after you create it
	  so that the task waiting on this semaphore will block until given by
	  another task. */
	xSemaphoreTake( xBinarySemaphore_HS_PC, 0);
	uxPriority_HS_PC = uxTaskPriorityGet(NULL);
	Serial.print("vTask_HallSensor_PulseCount		Priority: ");				Serial.println(uxPriority_HS_PC);

	/* As per most tasks, this task is implemented within an infinite loop. */
	for( ;; )
	{
		uxPriority_HS_PC = uxTaskPriorityGet(NULL);
		Serial.print("vTask_HallSensor_PulseCount	for( ;; )	Priority: ");	Serial.println(uxPriority_HS_PC);

		/* Use the semaphore to wait for the event.  The semaphore was created
    	before the scheduler was started so before this task ran for the first
    	time.  The task blocks indefinitely meaning this function call will only
    	return once the semaphore has been successfully obtained - so there is no
    	need to check the returned value. */
		xSemaphoreTake( xBinarySemaphore_HS_PC, portMAX_DELAY );
//		Serial.println("vTask_HallSensor_PulseCount	xSemaphoreTake  HS_PC  ");
		detachInterrupt(digitalPinToInterrupt(SNSR_PIN_D0));
		vTaskDelay(xTicksToWait/50);
		attachInterrupt(digitalPinToInterrupt(SNSR_PIN_D0), &vHallSensor_INT, FALLING);
		Serial.println("vTask_HallSensor_PulseCount	HS_PC detachInterrupt  vTaskDelay  attachInterrupt HS_PC");

		pulseCount++;
		kmCount++;
		vTaskDelay(xTicksToWait/20);

		Serial.print("vTask_HallSensor_PulseCount	pulseCount: ");	Serial.println(pulseCount);

		count++;
		/* To get here the event must have occurred.  Process the event (in this
    	case we just print out a message). */
		Serial.print( "vTask_HallSensor_PulseCount\tcount:" );		Serial.println(count);
		Serial.flush();
		/* We want this task to execute exactly every 250 milliseconds.  As per
		 the vTaskDelay() function, time is measured in ticks, and the
		 portTICK_PERIOD_MS constant is used to convert this to milliseconds.
		 xLastWakeTime is automatically updated within vTaskDelayUntil() so does not
		 have to be updated by this task code. */
//		vTaskDelayUntil(&xLastWakeTime, xTicksToWait);
	}
}
/*-----------------------------------------------------------*/
static void vTask_GPS_Runner82( void *pvParameters )
{
	TickType_t xLastWakeTime,
				last,
				current_millis;
	const TickType_t xTicksToWait = 100 / portTICK_PERIOD_MS;
	portBASE_TYPE xStatus;

	xGPS xStructure_GPS_to_Send;

	int count = 0;

	/* The xLastWakeTime variable needs to be initialized with the current tick
	 count.  Note that this is the only time we access this variable.  From this
	 point on xLastWakeTime is managed automatically by the vTaskDelayUntil()
	 API function. */
	xLastWakeTime = xTaskGetTickCount();

	uxPriority_GPSRunner = uxTaskPriorityGet(NULL);
	Serial.print("vTask_GPS_Runner82	Priority: ");		Serial.println(uxPriority_GPSRunner);

	/* As per most tasks, this task is implemented within an infinite loop. */
	for( ;; )
	{
		uxPriority_GPSRunner = uxTaskPriorityGet(NULL);
		Serial.print("vTask_GPS_Runner82	for( ;; )	Priority: ");	Serial.println(uxPriority_GPSRunner);

		current_millis = xTaskGetTickCount();
		Serial.print("vTask_GPS_Runner82	current_millis: ");			Serial.println(current_millis);

		// Dispatch incoming characters
		while (neogps.available() > 0){
			gps.encode(neogps.read());
		}
		if (gps.location.isUpdated())
		{
			Serial.print(F("LOCATION   Fix Age="));
			Serial.print(gps.location.age());
			Serial.print(F("ms Raw Lat="));
			Serial.print(gps.location.rawLat().negative ? "-" : "+");
			Serial.print(gps.location.rawLat().deg);
			Serial.print("[+");
			Serial.print(gps.location.rawLat().billionths);
			Serial.print(F(" billionths],  Raw Long="));
			Serial.print(gps.location.rawLng().negative ? "-" : "+");
			Serial.print(gps.location.rawLng().deg);
			Serial.print("[+");
			Serial.print(gps.location.rawLng().billionths);
			Serial.print(F(" billionths],  Lat="));
			Serial.print(gps.location.lat(), 6);
			Serial.print(F(" Long="));
			Serial.println(gps.location.lng(), 6);
		}
		else if (gps.date.isUpdated())
		{
			Serial.print(F("DATE       Fix Age="));
			Serial.print(gps.date.age());
			Serial.print(F("ms Raw="));
			Serial.print(gps.date.value());
			Serial.print(F(" Year="));
			Serial.print(gps.date.year());
			Serial.print(F(" Month="));
			Serial.print(gps.date.month());
			Serial.print(F(" Day="));
			Serial.println(gps.date.day());
		}
		else if (gps.time.isUpdated())
		{
			Serial.print(F("TIME       Fix Age="));
			Serial.print(gps.time.age());
			Serial.print(F("ms Raw="));
			Serial.print(gps.time.value());
			Serial.print(F(" Hour="));
			Serial.print(gps.time.hour());
			Serial.print(F(" Minute="));
			Serial.print(gps.time.minute());
			Serial.print(F(" Second="));
			Serial.print(gps.time.second());
			Serial.print(F(" Hundredths="));
			Serial.println(gps.time.centisecond());
		}
		else if (gps.speed.isUpdated())
		{
			Serial.print(F("SPEED      Fix Age="));
			Serial.print(gps.speed.age());
			Serial.print(F("ms Raw="));
			Serial.print(gps.speed.value());
			Serial.print(F(" Knots="));
			Serial.print(gps.speed.knots());
			Serial.print(F(" MPH="));
			Serial.print(gps.speed.mph());
			Serial.print(F(" m/s="));
			Serial.print(gps.speed.mps());
			Serial.print(F(" km/h="));
			Serial.println(gps.speed.kmph());
		}
		else if (gps.course.isUpdated())
		{
			Serial.print(F("COURSE     Fix Age="));
			Serial.print(gps.course.age());
			Serial.print(F("ms Raw="));
			Serial.print(gps.course.value());
			Serial.print(F(" Deg="));
			Serial.println(gps.course.deg());
		}
		else if (gps.satellites.isUpdated())
		{
			Serial.print(F("SATELLITES Fix Age="));
			Serial.print(gps.satellites.age());
			Serial.print(F("ms Value="));
			Serial.println(gps.satellites.value());
		}
		else if (gps.hdop.isUpdated())
		{
			Serial.print(F("HDOP       Fix Age="));
			Serial.print(gps.hdop.age());
			Serial.print(F("ms raw="));
			Serial.print(gps.hdop.value());
			Serial.print(F(" hdop="));
			Serial.println(gps.hdop.hdop());
		}
		else if (current_millis - last > 5000)
		{
			Serial.println("vTask_GPS_Runner82	if (current_millis - last > 5000)");

			Serial.print(F("DIAGS      Chars="));
			Serial.print(gps.charsProcessed());
			Serial.print(F(" Sentences-with-Fix="));
			Serial.print(gps.sentencesWithFix());
			Serial.print(F(" Failed-checksum="));
			Serial.print(gps.failedChecksum());
			Serial.print(F(" Passed-checksum="));
			Serial.println(gps.passedChecksum());

			if (gps.charsProcessed() < 10)
				Serial.println(F("WARNING: No GPS data.  Check wiring."));

			last = xTaskGetTickCount();
			Serial.print("vTask_GPS_Runner82	last: ");
			Serial.println(last);
		}

		vTaskDelay(xTicksToWait/10);

		count++;
		Serial.print("vTask_GPS_Runner82	count");			Serial.println(count);
		Serial.flush();
		/* We want this task to execute exactly every 250 milliseconds.  As per
		 the vTaskDelay() function, time is measured in ticks, and the
		 portTICK_PERIOD_MS constant is used to convert this to milliseconds.
		 xLastWakeTime is automatically updated within vTaskDelayUntil() so does not
		 have to be updated by this task code. */
		vTaskDelayUntil(&xLastWakeTime, 50*xTicksToWait);	//5s
		Serial.println("vTask_GPS_Runner82	vTaskDelayUntil 5s");
	}
}

static void vTask_GPS_init( void *pvParameters )
{
	TickType_t xLastWakeTime,
				current_millis;
	const TickType_t xTicksToWait = 100 / portTICK_PERIOD_MS;
	portBASE_TYPE xStatus;

	xGPS 		xStructure_GPS_to_Send;
	xHallSensor xStructure_HS_to_Send;

	int count = 0;
	int count_sat_srch	= 0;

	/* The xLastWakeTime variable needs to be initialized with the current tick
	 count.  Note that this is the only time we access this variable.  From this
	 point on xLastWakeTime is managed automatically by the vTaskDelayUntil()
	 API function. */
	xLastWakeTime = xTaskGetTickCount();

	uxPriority_GPS_init = uxTaskPriorityGet(NULL);
	Serial.print("vTask_GPS_init		Priority: ");		Serial.println(uxPriority_GPS_init);

	//Desenhar Botoes
	tft.fillRoundRect(207, 0, 33, 129, 10, ST77XX_BLUE);		//fillRoundRect(int16_t x0, int16_t y0, int16_t w, int16_t h, int16_t radius, uint16_t color);

	tft.fillCircle(223, 16, 15, ST77XX_RED);			//B1	//fillCircle(int16_t x0, int16_t y0, int16_t r, uint16_t color);

	tft.fillCircle(223, 48, 15, ST77XX_BLACK);			//B2
	tft.drawCircle(223, 48, 15, ST77XX_GREEN);			//B2	//drawCircle(int16_t x0, int16_t y0, int16_t r, uint16_t color);

	tft.fillCircle(223, 80, 15, ST77XX_BLACK);			//B3
	tft.drawCircle(223, 80, 15, ST77XX_YELLOW);			//B3

	tft.fillCircle(223, 112, 15, ST77XX_CYAN);			//B4
	vTaskDelay(xTicksToWait/10);

//	Serial.println("vTask_GPS_init	tft.botoes");

	tft.setCursor(5, 5);	tft.setTextColor(ST77XX_CYAN);	tft.setTextSize(3);		//day
	tft.printf("01");
							tft.setTextColor(ST77XX_CYAN);	tft.setTextSize(2);		//month
	tft.printf("01");
	tft.setCursor(109, 5);	tft.setTextColor(ST77XX_CYAN);	tft.setTextSize(3);		//hour
	tft.printf("00");		tft.print(":");
	tft.printf("00");
	vTaskDelay(xTicksToWait/10);

//	Serial.println("vTask_GPS_init	data");

	xSemaphoreTake( xCountingSemaphore_B4, 0);

	xStructure_GPS_to_Send.day		= 1;
	xStructure_GPS_to_Send.hour		= 0;
	xStructure_GPS_to_Send.km 		= 0;
	xStructure_GPS_to_Send.km_odo	= 0;
	xStructure_GPS_to_Send.minute	= 0;
	xStructure_GPS_to_Send.month	= 1;
	xStructure_GPS_to_Send.satellite= 0;
	xStructure_GPS_to_Send.velc		= 0;

//	xStructure_HS_to_Send.velc		= 0;
//	xStructure_HS_to_Send.km		= 0;
//	xStructure_HS_to_Send.km_odo	= 0;
	vTaskDelay(xTicksToWait/10);

//	Serial.println("vTask_GPS_init	escrever na xStructure_GPS_to_Send");
//	Serial.print("vTask_GPS_init	day: ");		Serial.println(xStructure_GPS_to_Send.day);
//	Serial.print("vTask_GPS_init	hour: ");		Serial.println(xStructure_GPS_to_Send.hour);
//	Serial.print("vTask_GPS_init	km: ");			Serial.println(xStructure_GPS_to_Send.km);
//	Serial.print("vTask_GPS_init	km_odo: ");		Serial.println(xStructure_GPS_to_Send.km_odo);
//	Serial.print("vTask_GPS_init	minute: ");		Serial.println(xStructure_GPS_to_Send.minute);
//	Serial.print("vTask_GPS_init	month: ");		Serial.println(xStructure_GPS_to_Send.month);
//	Serial.print("vTask_GPS_init	satellite: ");	Serial.println(xStructure_GPS_to_Send.satellite);
//	Serial.print("vTask_GPS_init	velc: ");		Serial.println(xStructure_GPS_to_Send.velc);
//	vTaskDelay(xTicksToWait/10);

	/* As per most tasks, this task is implemented within an infinite loop. */
	for( ;; )
	{
		uxPriority_GPS_init = uxTaskPriorityGet(NULL);
		Serial.print("vTask_GPS_init	for( ;; )	Priority: ");	Serial.println(uxPriority_GPS_init);

		current_millis = xTaskGetTickCount();
		Serial.print("vTask_GPS_init	current_millis: ");			Serial.println(current_millis);

		// Dispatch incoming characters
		while (neogps.available() > 0){
			gps.encode(neogps.read());
		}

		count_sat_srch++;
		vTaskDelay(xTicksToWait/10);

		if (gps.date.isValid()){
			Serial.println("vTask_GPS_init	if (gps.date.isValid)");
			xStructure_GPS_to_Send.day		= (int)gps.date.day();
			xStructure_GPS_to_Send.month	= (int)gps.date.month();
			vTaskDelay(xTicksToWait/10);
		}
		if (gps.time.isValid()){
			Serial.println("vTask_GPS_init	if (gps.time.isValid)");
			xStructure_GPS_to_Send.hour		= (int)gps.time.hour();
			xStructure_GPS_to_Send.minute	= (int)gps.time.minute();
			vTaskDelay(xTicksToWait/10);
		}
		if (gps.satellites.isValid()){
			Serial.println("vTask_GPS_init	if (gps.satellites.isValid)");
			xStructure_GPS_to_Send.satellite= (int)gps.satellites.value();
			vTaskDelay(xTicksToWait/10);
		}
		if (gps.speed.isValid()){
			Serial.println("vTask_GPS_init	if (gps.speed.isValid)");
			xStructure_GPS_to_Send.velc		= 0;	//(unsigned long)gps.speed.kmph();
			xStructure_HS_to_Send.velc		= 0;
			vTaskDelay(xTicksToWait/10);
		}
		if (gps.hdop.isValid() && gps.hdop.hdop() < 8){		//verificar que valores são razoavelmente bons
			Serial.println("vTask_GPS_init	if (gps.hdop.isValid)");
			page++;
			vTaskDelay(xTicksToWait/10);
		}
		if (gps.location.isValid()){
			xStructure_GPS_to_Send.km 		= 0;	//(unsigned long)gps.distanceBetween(lat1, long1, lat2, long2)
			xStructure_GPS_to_Send.km_odo	= 0;
			xStructure_HS_to_Send.km 		= 0;
			xStructure_HS_to_Send.km_odo	= 0;
			Serial.println("vTask_GPS_init	if (gps.location.isValid)");
			vTaskDelay(xTicksToWait/10);
		}

		Serial.print("vTask_GPS_init	day: ");		Serial.println(xStructure_GPS_to_Send.day);
		Serial.print("vTask_GPS_init	hour: ");		Serial.println(xStructure_GPS_to_Send.hour);
		Serial.print("vTask_GPS_init	km: ");			Serial.println(xStructure_GPS_to_Send.km);
		Serial.print("vTask_GPS_init	km_odo: ");		Serial.println(xStructure_GPS_to_Send.km_odo);
		Serial.print("vTask_GPS_init	minute: ");		Serial.println(xStructure_GPS_to_Send.minute);
		Serial.print("vTask_GPS_init	month: ");		Serial.println(xStructure_GPS_to_Send.month);
		Serial.print("vTask_GPS_init	satellite: ");	Serial.println(xStructure_GPS_to_Send.satellite);
		Serial.print("vTask_GPS_init	velc: ");		Serial.println(xStructure_GPS_to_Send.velc);

		if (count_sat_srch > 30){
			//Escrever mensagem
			tft.setCursor(0,125);	tft.setTextColor(ST77XX_CYAN);	tft.setTextSize(3);
			tft.println("No Satellite    Signal!");
			tft.setCursor(0,175);	tft.setTextColor(ST77XX_CYAN);	tft.setTextSize(3);
			tft.println("  Wish   to    Proceed?");

			tft.fillCircle(189,210, 9, ST77XX_CYAN);	//fillCircle(int16_t x0, int16_t y0, int16_t r, uint16_t color);
			vTaskDelay(xTicksToWait/10);
		}

		if (page != -1){
			xStatus = xQueueSendToBack(xQueue_Dados_HS, &xStructure_HS_to_Send, xTicksToWait);
			if( xStatus != pdPASS )
			{
				Serial.println( "vTask_GPS_init: xStatus : Could not send to the queue: xQueue_Dados_HS.\r\n" );
				vTaskDelay(xTicksToWait/10);
			}
			else{
				Serial.println("vTask_GPS_init	xStatus	sent: xQueue_Dados_HS");
				vTaskDelay(xTicksToWait/10);
			}

			xStatus = xQueueSendToBack(xQueue_Dados_GPS, &xStructure_GPS_to_Send, xTicksToWait);
			Serial.println("vTask_GPS_init	xQueueSendToBack	xQueue_Dados_GPS");

			if(xStatus == pdPASS){
				Serial.println("vTask_GPS_init	xStatus	sent: xQueue_Dados_GPS");
			//apagar mensagem
				tft.setCursor(0,125);	tft.setTextColor(ST77XX_BLACK);	tft.setTextSize(3);
				tft.println("No Satellite    Signal!");
				tft.setCursor(0,175);	tft.setTextColor(ST77XX_BLACK);	tft.setTextSize(3);
				tft.println("  Wish   to    Proceed?");
				tft.fillCircle(189,210, 9, ST77XX_BLACK);	//fillCircle(int16_t x0, int16_t y0, int16_t r, uint16_t color);
				vTaskDelay(xTicksToWait/10);
			/////////////////
				uxPriority_B1		= 3;
				uxPriority_B2		= 2;
				uxPriority_B3		= 3;
//				uxPriority_B4		= 1;

				uxPriority_GPS_init	= 0;
				uxPriority_GPS		= 2;
				uxPriority_HS		= 3;
				uxPriority_SW		= 3;
				uxPriority_LCD		= 4;
//				uxPriority_LEDs		= 1;

				uxPriority_GPSRunner= 2;
				uxPriority_HS_PC	= 4;
				vTaskDelay(xTicksToWait/10);

				vTaskPrioritySet( xTask_B1_Handle,	uxPriority_B1);
				Serial.println("vTask_GPS_init	vTaskPrioritySet( xTask_B1_Handle,	4);");
				vTaskPrioritySet( xTask_B2_Handle,	uxPriority_B2);
				Serial.println("vTask_GPS_init	vTaskPrioritySet( xTask_B2_Handle,	2);");
				vTaskPrioritySet( xTask_B3_Handle, 	uxPriority_B3);
				Serial.println("vTask_GPS_init	vTaskPrioritySet( xTask_B3_Handle, 	3);");
//				vTaskPrioritySet( xTask_B4_Handle,	uxPriority_B4);
//				Serial.println("vTask_GPS_init	vTaskPrioritySet( xTask_B4_Handle,	1);");

				vTaskPrioritySet( xTask_HS_Handle, 	uxPriority_HS);
				Serial.println("vTask_GPS_init	vTaskPrioritySet( xTask_HS_Handle, 	3);");
				vTaskPrioritySet( xTask_SW_Handle, 	uxPriority_SW);
				Serial.println("vTask_GPS_init	vTaskPrioritySet( xTask_SW_Handle, 	3);");
//				vTaskPrioritySet( xTask_LEDs_Handle,uxPriority_LEDs);
//				Serial.println("vTask_GPS_init	vTaskPrioritySet( xTask_LEDs_Handle,1);");
				vTaskPrioritySet( xTask_LCD_Handle, uxPriority_LCD);
				Serial.println("vTask_GPS_init	vTaskPrioritySet( xTask_LCD_Handle, 4);");
				vTaskPrioritySet( xTask_GPS_Handle, uxPriority_GPS);
				Serial.println("vTask_GPS_init	vTaskPrioritySet( xTask_GPS_Handle, 2);");
				vTaskPrioritySet( xTask_HS_PC_Handle, 	uxPriority_HS_PC);
				Serial.println("vTask_GPS_init	vTaskPrioritySet( xTask_HS_PC_Handle,4);");
				vTaskDelay(xTicksToWait/10);

				xSemaphoreTake(xMutex, portMAX_DELAY);
				{
					/* ativar todas as task's suspensas	*/
					vTaskResume(xTask_B1_Handle);
					Serial.println("vTask_GPS_init	vTaskResume(xTask_B1_Handle)");
					vTaskResume(xTask_B2_Handle);
					Serial.println("vTask_GPS_init	vTaskResume(xTask_B2_Handle)");
					vTaskResume(xTask_B3_Handle);
					Serial.println("vTask_GPS_init	vTaskResume(xTask_B3_Handle)");
//					vTaskResume(xTask_B4_Handle);
//					Serial.println("vTask_GPS_init	vTaskResume(xTask_B4_Handle)");

					vTaskResume(xTask_LCD_Handle);
					Serial.println("vTask_GPS_init	vTaskResume(xTask_LCD_Handle)");
					vTaskResume(xTask_HS_PC_Handle);
					Serial.println("vTask_GPS_init	vTaskResume(xTask_HS_PC_Handle)");
					vTaskResume(xTask_HS_Handle);
					Serial.println("vTask_GPS_init	vTaskResume(xTask_HS_Handle)");
					vTaskResume(xTask_GPS_Handle);
					Serial.println("vTask_GPS_init	vTaskResume(xTask_GPS_Handle)");
					vTaskResume(xTask_SW_Handle);
					Serial.println("vTask_GPS_init	vTaskResume(xTask_SW_Handle)");
					vTaskResume(xTask_LEDs_Handle);
					Serial.println("vTask_GPS_init	vTaskResume(xTask_LEDs_Handle)");
					/*									*/
				}
				xSemaphoreGive(xMutex);

				vTaskDelete(NULL);
				Serial.println("vTask_GPS_init	Messages from the Hereafter!!!");
			}
			else{
				Serial.println( "vTask_GPS_init: xStatus : Could not send to the queue: xQueue_Dados_GPS.\r\n" );
				vTaskDelay(xTicksToWait/10);
			}
		}

		count++;
		Serial.print("vTask_GPS_init	count_sat_srch");	Serial.println(count_sat_srch);
		Serial.print("vTask_GPS_init	count");			Serial.println(count);
		Serial.flush();

		/* We want this task to execute exactly every 250 milliseconds.  As per
		 the vTaskDelay() function, time is measured in ticks, and the
		 portTICK_PERIOD_MS constant is used to convert this to milliseconds.
		 xLastWakeTime is automatically updated within vTaskDelayUntil() so does not
		 have to be updated by this task code. */
		vTaskDelayUntil(&xLastWakeTime, 10*xTicksToWait);	//1s
		Serial.println("vTask_GPS_init	vTaskDelayUntil 1s");
	}
}

static void vTask_GPS(void *pvParameters) {
	TickType_t xLastWakeTime,
				current_millis;

	const TickType_t xTicksToWait = 100 / portTICK_PERIOD_MS;

	portBASE_TYPE xStatus;

	xGPS xSendStructure;

	double	lat1,
			long1,
			lat2,
			long2;

	int count	= 0;
	/* The xLastWakeTime variable needs to be initialized with the current tick
	 count.  Note that this is the only time we access this variable.  From this
	 point on xLastWakeTime is managed automatically by the vTaskDelayUntil()
	 API function. */
	xLastWakeTime = xTaskGetTickCount();

	uxPriority_GPS = uxTaskPriorityGet(NULL);
	Serial.print("vTask_GPS		Priority: ");		Serial.println(uxPriority_GPS);

	if (gps.location.isValid()){
		lat1	= gps.location.lat();
		long1	= gps.location.lng();
		Serial.println("vTask_GPS	if (gps.location.isValid())");
		Serial.print("vTask_GPS	lat1: ");	Serial.println(lat1);
		Serial.print("vTask_GPS	long1: ");	Serial.println(long1);
		vTaskDelay(xTicksToWait/10);
	}

	for (;;) {
		uxPriority_GPS = uxTaskPriorityGet(NULL);
		Serial.print("vTask_GPS	for (;;)	Priority: ");		Serial.println(uxPriority_GPS);

		current_millis = xTaskGetTickCount();
//		Serial.print("vTask_GPS	current_millis:");	Serial.println(current_millis);

		if (reset_GPS){
			Serial.print("vTask_GPS	uxPriority_GPS: ");		Serial.println(uxPriority_GPS);
			reset_GPS 	= false;
			vTaskDelay(xTicksToWait/10);

			xSendStructure.km = 0;
			Serial.print("vTask_GPS	km: ");		Serial.println(xSendStructure.km);

			xStatus = xQueueSendToBack(xQueue_Dados_GPS, &xSendStructure, xTicksToWait);
			if(xStatus == pdPASS)
				Serial.println("vTask_GPS:	xStatus	sent: xQueue_Dados_GPS");
			else
				Serial.println("vTask_GPS:	xStatus : Could not send to the queue: xQueue_Dados_GPS.\r\n");
			vTaskDelay(xTicksToWait/10);

			uxPriority_GPS = 2;
			vTaskPrioritySet( xTask_GPS_Handle,	uxPriority_GPS);
			vTaskDelay(xTicksToWait/10);
		}
	//MUTEX//
		if( gps.date.isValid()		){
			xSendStructure.day		= (int)gps.date.day();
			xSendStructure.month	= (int)gps.date.month();
		}
		if( gps.time.isValid()		){
			xSendStructure.hour		= ((int)gps.time.hour() - 1);		//GreenWhitch MediteRainIan
			if (xSendStructure.hour == -1)
				xSendStructure.hour = 11;
			if (xSendStructure.hour == 0)
				xSendStructure.hour = 12;
			xSendStructure.minute	= (int)gps.time.minute();
		}
		if( gps.satellites.isValid()){
			xSendStructure.satellite= (int)gps.satellites.value();
		}
		if( gps.hdop.isValid()		){
			Serial.println("vTask_GPS	if (gps.hdop.isValid)");
		}
		else{
			Serial.println("Algo de errado se passou-se com o Almanaque, Morty!!!");
		}
		if(running){
			xSemaphoreTake(xMutex, portMAX_DELAY);
			{
				if ( gps.location.isValid()	){
					lat2	= gps.location.lat();
					long2	= gps.location.lng();

					xSendStructure.km 		+= (float)gps.distanceBetween(lat1, long1, lat2, long2) / 1000; //[km]
					xSendStructure.km_odo	+= (float)gps.distanceBetween(lat1, long1, lat2, long2) / 1000;

					lat1	= lat2;
					long1	= long2;
				}
				if( gps.speed.isValid()	){
					xSendStructure.velc		= (float)gps.speed.kmph();
				}
				Serial.print("vTask_GPS	lat1: ");		Serial.println(lat1);
				Serial.print("vTask_GPS	long1: ");		Serial.println(long1);
				Serial.print("vTask_GPS	lat2: ");		Serial.println(lat2);
				Serial.print("vTask_GPS	long2: ");		Serial.println(long2);
				Serial.print("vTask_GPS	km: ");			Serial.println(xSendStructure.km);
				Serial.print("vTask_GPS	km_odo: ");		Serial.println(xSendStructure.km_odo);
				Serial.print("vTask_GPS	day: ");		Serial.println(xSendStructure.day);
				Serial.print("vTask_GPS	month: ");		Serial.println(xSendStructure.month);
				Serial.print("vTask_GPS	hour: ");		Serial.println(xSendStructure.hour);
				Serial.print("vTask_GPS	minute: ");		Serial.println(xSendStructure.minute);
				Serial.print("vTask_GPS	satellite: ");	Serial.println(xSendStructure.satellite);
				Serial.print("vTask_GPS	velc: ");		Serial.println(xSendStructure.velc);
				Serial.print("vTask_GPS	lat1: ");		Serial.println(lat1);
				Serial.print("vTask_GPS	long1: ");		Serial.println(long1);

				xStatus = xQueueSendToBack(xQueue_Dados_GPS, &xSendStructure, xTicksToWait);
				if(xStatus == pdPASS)
					Serial.println("vTask_GPS:	xStatus	sent: xQueue_Dados_GPS");
				else
					Serial.println("vTask_GPS:	xStatus : Could not send to the queue: xQueue_Dados_GPS.\r\n");
			}
			xSemaphoreGive(xMutex);
		//FIM MUTEX
		}
		else{
			xSendStructure.velc	= 0;
			xStatus = xQueueSendToBack(xQueue_Dados_GPS, &xSendStructure, xTicksToWait);
			if( xStatus != pdPASS )
				Serial.println( "vTask_GPS: xStatus : Could not send to the queue: xQueue_Dados_GPS.\r\n" );
			else
				Serial.println("vTask_GPS	xStatus	sent: xQueue_Dados_GPS");
		}
		count++;
		Serial.print("vTask_GPS	count");
		Serial.println(count);
		Serial.flush();
		/* We want this task to execute exactly every 250 milliseconds.  As per
		 the vTaskDelay() function, time is measured in ticks, and the
		 portTICK_PERIOD_MS constant is used to convert this to milliseconds.
		 xLastWakeTime is automatically updated within vTaskDelayUntil() so does not
		 have to be updated by this task code. */
		vTaskDelayUntil(&xLastWakeTime, 10*xTicksToWait);	//1s
	}
}

static void vTask_HallSensor( void *pvParameters ){
	portBASE_TYPE xStatus;

	const TickType_t xTicksToWait = 100 / portTICK_PERIOD_MS;

	TickType_t	xLastWakeTime;

	xHallSensor xSendStructure;

	float 	INCHES_TO_miliMETER 	= 25.4;
	float 	INCHES_TO_kiloMETER 	= INCHES_TO_miliMETER / 1000000;

	int count = 0;

/**********************************************************************************************************/
//	https://github.com/lily-osp/rpm-meter/blob/main/rpm_meter.ino.ino
	// Global variables
	unsigned long UPDATE_INTERVAL = 1000; // Update interval in milliseconds
	unsigned long lastUpdateTime = 0;

	float rpm = 0;

	unsigned long currentTime = xTaskGetTickCount();
	unsigned long currentPulseCount;
	unsigned long elapsedTime;
/**********************************************************************************************************/

	xLastWakeTime = xTaskGetTickCount();

	uxPriority_HS = uxTaskPriorityGet(NULL);
	Serial.print("vTask_HallSensor		Priority: ");		Serial.println(uxPriority_HS);

	for( ;; )
	{
		Serial.flush();
		uxPriority_HS = uxTaskPriorityGet(NULL);
		Serial.print("vTask_HallSensor	for( ;; )	Priority: ");		Serial.println(uxPriority_HS);

		if (reset_HS){
			Serial.print("vTask_HallSensor	ats uxPriority_HS: ");		Serial.println(uxPriority_HS);
			reset_HS 	= false;
			vTaskDelay(xTicksToWait/10);
			xSendStructure.km = 0;
			Serial.print("vTask_hallsensor	km: ");		Serial.println(xSendStructure.km);
			xStatus = xQueueSendToBack( xQueue_Dados_HS, &xSendStructure, xTicksToWait);
			if( xStatus != pdPASS )
				Serial.println( "vTask_hallsensor: xStatus : Could not send to the queue: xQueue_Dados_HS.\r\n" );
			else
				Serial.println("vTask_hallsensor	xStatus	sent: xQueue_Dados_HS");
			vTaskDelay(xTicksToWait/10);

			uxPriority_HS = 3;
			vTaskPrioritySet( xTask_HS_Handle,	uxPriority_HS);
			vTaskDelay(xTicksToWait/10);
		}
/**********************************************************************************************************/
//	https://github.com/lily-osp/rpm-meter/blob/main/rpm_meter.ino.ino
/*
			void countPulse() {
				pulseCount++;
			}
			void loop() {
				unsigned long currentTime = millis();

				if (currentTime - lastUpdateTime >= UPDATE_INTERVAL) {
					updateRPM();
					displayRPM();
					lastUpdateTime = currentTime;
				}
			}
			void initializeHallSensor() {
				pinMode(HALL_SENSOR_PIN, INPUT_PULLUP);
				attachInterrupt(digitalPinToInterrupt(HALL_SENSOR_PIN), countPulse, FALLING);
			}
			void updateRPM() {
				noInterrupts();
				unsigned long currentPulseCount = pulseCount;
				pulseCount = 0;
				interrupts();

				unsigned long elapsedTime = millis() - lastUpdateTime;
				rpm = (currentPulseCount / 2.0) * (60000.0 / elapsedTime);
			}
*/
/**********************************************************************************************************/
		if(running){
		//MUTEX//
			Serial.println("vTask_hallsensor	Antes de xSemaphoreTake(xMutex_HS, portMAX_DELAY);");
			xSemaphoreTake(xMutex, portMAX_DELAY);
			{
				Serial.println("vTask_hallsensor	Dentro de xMutex_HS");

				currentTime = xTaskGetTickCount();
				if (currentTime - lastUpdateTime >= UPDATE_INTERVAL) {
					currentPulseCount = pulseCount;
					pulseCount = 0;

					elapsedTime = xTaskGetTickCount() - lastUpdateTime;
					rpm = (currentPulseCount / 2.0 ) * (60000.0 / elapsedTime);

					lastUpdateTime = currentTime;
				}
				Serial.print("currentTime: ");		Serial.println(currentTime);
				Serial.print("lastUpdateTime: ");	Serial.println(lastUpdateTime);
				Serial.print("currentPulseCount: ");Serial.println(currentPulseCount);
				Serial.print("elapsedTime: ");		Serial.println(elapsedTime);
				Serial.print("rpm: ");				Serial.println(rpm);

				Serial.flush();
				//km/h = D * RPM * 0.001885
				//D = 0.0000254 * def_size [km]
				xSendStructure.velc		 = def_size * INCHES_TO_kiloMETER * PI * rpm * 60;	//[km/h]
				xSendStructure.km		+= def_size * INCHES_TO_kiloMETER * PI * kmCount;	//[km]
				xSendStructure.km_odo	+= def_size * INCHES_TO_kiloMETER * PI * kmCount;	//[km]
				kmCount = 0;

				Serial.println("vTask_hallsensor	xSendStructure");
				Serial.print("vTask_hallsensor	vel: ");	Serial.println(xSendStructure.velc);
				Serial.print("vTask_hallsensor	km: ");		Serial.println(xSendStructure.km);
				Serial.print("vTask_hallsensor	km_odo: ");	Serial.println(xSendStructure.km_odo);

				xStatus = xQueueSendToBack( xQueue_Dados_HS, &xSendStructure, xTicksToWait);
				if( xStatus != pdPASS )
					Serial.println( "vTask_hallsensor: xStatus : Could not send to the queue: xQueue_Dados_HS.\r\n" );
				else
					Serial.println("vTask_hallsensor	xStatus	sent: xQueue_Dados_HS");
			}
			xSemaphoreGive(xMutex);
		//FIM MUTEX
		}
		else{
			pulseCount = 0;
			xSendStructure.velc	= 0;
			xStatus = xQueueSendToBack( xQueue_Dados_HS, &xSendStructure, xTicksToWait);
			if( xStatus != pdPASS )
				Serial.println( "vTask_hallsensor: xStatus : Could not send to the queue: xQueue_Dados_HS.\r\n" );
			else
				Serial.println("vTask_hallsensor	xStatus	sent: xQueue_Dados_HS");
		}
		count++;
		Serial.print("vTask_hallsensor	count");
		Serial.println(count);
		Serial.flush();
		/* We want this task to execute exactly every 250 milliseconds.  As per
		 the vTaskDelay() function, time is measured in ticks, and the
		 portTICK_PERIOD_MS constant is used to convert this to milliseconds.
		 xLastWakeTime is automatically updated within vTaskDelayUntil() so does not
		 have to be updated by this task code. */
//		vTaskDelayUntil(&xLastWakeTime, 10*xTicksToWait);
//		Serial.println("vTaskDelayUntil 1s");

		vTaskDelayUntil(&xLastWakeTime, 10*xTicksToWait);	//1s
		Serial.println("vTask_hallsensor	vTaskDelayUntil	1s");
	}
}

static void vTask_StopWatch( void *pvParameters )
{
	TickType_t 	xLastWakeTime,
				last_tick,
				current_tick,
				elapsed_Time		= 0,
				elapsed_Time_odo	= 0;
	const TickType_t xTicksToWait = 100 / portTICK_PERIOD_MS;
	portBASE_TYPE 	xStatus;

	xStopWatch xSendStructure;

	int count = 0;

	/*****************************************************************************************
		https://how2electronics.com/stopwatch-using-esp32-lcd-with-start-stop-reset-button/
	*****************************************************************************************/
	/* The xLastWakeTime variable needs to be initialized with the current tick
	 count.  Note that this is the only time we access this variable.  From this
	 point on xLastWakeTime is managed automatically by the vTaskDelayUntil()
	 API function. */
	xLastWakeTime = xTaskGetTickCount();
	last_tick = xLastWakeTime;


	/* Note that when you create a binary semaphore in FreeRTOS, it is ready
	  to be taken, so you may want to take the semaphore after you create it
	  so that the task waiting on this semaphore will block until given by
	  another task. */
	uxPriority_SW = uxTaskPriorityGet(NULL);
	Serial.print("vTask_StopWatch		Priority: ");		Serial.println(uxPriority_SW);

	/* As per most tasks, this task is implemented within an infinite loop. */
	for( ;; )
	{
		uxPriority_SW = uxTaskPriorityGet(NULL);
		Serial.print("vTask_StopWatch	for(;;)	Priority: ");		Serial.println(uxPriority_SW);

		if (reset){
			running = false;
			start	= false;
			reset 	= false;
			elapsed_Time = 0;

			xSendStructure.hour		= ((((unsigned long)elapsed_Time / 60) / 60) % 60000) / 1000;
			xSendStructure.minute	= (((unsigned long)elapsed_Time / 60) % 60000) / 1000;
			xSendStructure.second	= ((unsigned long)elapsed_Time % 60000) / 1000;

			xSendStructure.hour_odo		= ((((unsigned long)elapsed_Time / 60) / 60) % 60000) / 1000;
			xSendStructure.minute_odo	= (((unsigned long)elapsed_Time / 60) % 60000) / 1000;
			xSendStructure.second_odo	= ((unsigned long)elapsed_Time_odo % 60000) / 1000;

			xStatus = xQueueSendToBack(xQueue_Dados_SW, &xSendStructure, xTicksToWait);
			if( xStatus != pdPASS )
				Serial.println( "vTask_StopWatch:	xStatus : Could not send to the queue: xQueue_Dados_SW.\r\n" );
			else
				Serial.println( "vTask_StopWatch:	xStatus	sent: xQueue_Dados_SW");

			uxPriority_SW		= 3;
			vTaskPrioritySet( xTask_SW_Handle,	uxPriority_SW);
		}
		if (start){
			running = true;
		}
		else{
			running	= false;
			current_tick = xTaskGetTickCount();
		}

		if (running){
			current_tick	 = xTaskGetTickCount();
			elapsed_Time 	+= current_tick - last_tick;
			elapsed_Time_odo+= current_tick - last_tick;
			last_tick 		 = current_tick;
		//MUTEX//
			xSemaphoreTake(xMutex, portMAX_DELAY);
			{
				elapsed_Time 	 = elapsed_Time 	* portTICK_PERIOD_MS;	//converter para ms
				elapsed_Time_odo = elapsed_Time_odo * portTICK_PERIOD_MS;	//converter para ms

				xSendStructure.hour		= ((((unsigned long)elapsed_Time / 60) / 60) % 60000) / 1000;
				xSendStructure.minute	= (((unsigned long)elapsed_Time / 60) % 60000) / 1000;
				xSendStructure.second	= ((unsigned long)elapsed_Time % 60000) / 1000;

				xSendStructure.hour_odo		= ((((unsigned long)elapsed_Time / 60) / 60) % 60000) / 1000;
				xSendStructure.minute_odo	= (((unsigned long)elapsed_Time / 60) % 60000) / 1000;
				xSendStructure.second_odo	= ((unsigned long)elapsed_Time_odo % 60000) / 1000;

				xStatus = xQueueSendToBack(xQueue_Dados_SW, &xSendStructure, xTicksToWait);
				if( xStatus != pdPASS )
					Serial.println( "vTask_StopWatch:	xStatus : Could not send to the queue: xQueue_Dados_SW.\r\n" );
				else
					Serial.println( "vTask_StopWatch:	xStatus	sent: xQueue_Dados_SW");
			}
			xSemaphoreGive(xMutex);
		//FIM MUTEX//
		}
		else{
			last_tick = xTaskGetTickCount();
		}
		count++;
		Serial.print("vTask_StopWatch	count");
		Serial.println(count);
		/* To get here the event must have occurred.  Process the event (in this
    	case we just print out a message). */
		Serial.flush();

		/* We want this task to execute exactly every 250 milliseconds.  As per
		 the vTaskDelay() function, time is measured in ticks, and the
		 portTICK_PERIOD_MS constant is used to convert this to milliseconds.
		 xLastWakeTime is automatically updated within vTaskDelayUntil() so does not
		 have to be updated by this task code. */
		xLastWakeTime = xTaskGetTickCount();
		vTaskDelayUntil(&xLastWakeTime, 10*xTicksToWait);	//1s
	}
}

static void vTask_LCD( void *pvParameters )
{
	//**	LCD		**//
	uint16_t	Display_Backround_Color = 	ST77XX_BLACK;
	uint16_t	Display_Text_Color 		=	ST77XX_CYAN;
	//**	***		**//
	TickType_t xLastWakeTime;
	const TickType_t xTicksToWait = 100 / portTICK_PERIOD_MS;
	portBASE_TYPE xStatus;

	xHallSensor		xReceiveStructure_HS;
	xGPS			xReceiveStructure_GPS;
	xStopWatch		xReceiveStructure_SW;
	xLEDs_DutyCycle xStructure_LED_DC_To_Send;

	int count = 0;

	uint16_t ADC_VALUE /*= analogRead(35)*/;
	uint16_t adc_percentage /*= int(100 * ADC_VALUE / 4095)*/;

	int	tab_Trip_x	= 50,
		tab_Odo_x	= 139,
		km_x		= 212,
		tab_SW_x,
		tab_SW_y	= 140,
		tab_GPS_y 	= 175,
		tab_HS_y	= 210;
	float	last_velc	= 0,
			last_km		= 0,

			last_tab_GPS_km_trip= 0,
			last_tab_GPS_km_odo	= 0,
			last_tab_HS_km_trip	= 0,
			last_tab_HS_km_odo	= 0;
	int	last_sat	= 0,
		last_day	= 1,
		last_month	= 1,
		last_hour	= 0,
		last_minute	= 0,
		last_SW_h	= 0,
		last_SW_m	= 0,
		last_SW_s	= 0,

		last_tab_SW_h_trip	= 0,
		last_tab_SW_m_trip	= 0,
		last_tab_SW_s_trip	= 0,
		last_tab_SW_h_odo	= 0,
		last_tab_SW_m_odo	= 0,
		last_tab_SW_s_odo	= 0,

		last_page	= -1;
	volatile float 	last_size_def	= 25;
	volatile bool	last_dark_mode	= true;

	/* The xLastWakeTime variable needs to be initialized with the current tick
	 count.  Note that this is the only time we access this variable.  From this
	 point on xLastWakeTime is managed automatically by the vTaskDelayUntil()
	 API function. */
	xLastWakeTime = xTaskGetTickCount();

	uxPriority_LCD = uxTaskPriorityGet(NULL);
	Serial.print("vTask_LCD		Priority: ");		Serial.println(uxPriority_LCD);

/*desenhar 1a vez*/
	//B1	//fillCircle(int16_t x0, int16_t y0, int16_t r, uint16_t color);
	tft.fillCircle(223, 16, 15, ST77XX_BLACK);
	tft.drawCircle(223, 16, 15, ST77XX_RED);
	tft.setCursor(212,9);	tft.setTextColor(ST77XX_RED);	tft.setTextSize(2);
	tft.println("ON");

	tft.setCursor(10, 60);		tft.setTextColor(Display_Text_Color);	tft.setTextSize(16);	//velc
	tft.printf("%2.0f",last_velc);
	tft.setCursor(190, 157);	tft.setTextColor(Display_Text_Color);	tft.setTextSize(2);	//km/h
	tft.print("km/h");

	tft.setCursor(5, 215);		tft.setTextColor(Display_Text_Color);	tft.setTextSize(3);		//km Trip
	tft.printf("%5.0f",last_km);										tft.print("km");

	tft.setCursor(140, 220);	tft.setTextColor(Display_Text_Color);	tft.setTextSize(2);		//SW Trip
	tft.printf("%02d",last_SW_h);										tft.print(":");
	tft.printf("%02d",last_SW_m);										tft.print(":");
	tft.printf("%02d",last_SW_s);
/*****************/
	vTaskDelay(xTicksToWait/10);

	/* As per most tasks, this task is implemented within an infinite loop. */
	for( ;; )
	{
		Serial.flush();
		uxPriority_LCD = uxTaskPriorityGet(NULL);
		Serial.print("vTask_LCD	for( ;; )	Priority: ");	Serial.println(uxPriority_LCD);
		//**	Battery		**//
		/*	https://github.com/juanpabloaj/lolin_d32_pro_with_epd_library/blob/1e2a2b7cb420fca00ffc11078ed21ce7098e127e/voltage_level/voltage_level.ino#L40
		*	  int ADC_VALUE = analogRead(35);
		*	  int adc_percentage = int(100 * ADC_VALUE / 4095);
		*														*/
		//**	*******		**//
		ADC_VALUE = analogRead(35);
		adc_percentage = 100 * (ADC_VALUE - 430) / 170;
		Serial.print("adc_percentage:");	Serial.println(adc_percentage);
		Serial.print("ADC_VALUE:");			Serial.println(ADC_VALUE);

		if (dark_mode){
			Serial.print("vTask_LCD	dark_mode: ");		Serial.println(dark_mode);
			Display_Backround_Color	= ST77XX_BLACK;
			Display_Text_Color 		= ST77XX_CYAN;
			vTaskDelay(xTicksToWait/10);
		}
		else{
			Serial.print("vTask_LCD	dark_mode: ");		Serial.println(dark_mode);
			Display_Backround_Color	= ST77XX_WHITE;
			Display_Text_Color 		= ST77XX_BLACK;
			vTaskDelay(xTicksToWait/10);
		}
	//**	Receber Queue's		**//
		xStatus = xQueueReceive(xQueue_Dados_HS, &xReceiveStructure_HS,	xTicksToWait);
		if (xStatus == pdPASS)
			Serial.println("vTask_LCD:	Queue Received: xQueue_Dados_HS\r\n");
		else
			Serial.println("vTask_LCD:	Could not receive from the queue: xQueue_Dados_HS.\r\n");

		xStatus = xQueueReceive(xQueue_Dados_GPS, &xReceiveStructure_GPS,	xTicksToWait);
		if (xStatus == pdPASS)
			Serial.println("vTask_LCD:	Queue Received: xQueue_Dados_GPS\r\n");
		else
			Serial.println("vTask_LCD:	Could not receive from the queue: xQueue_Dados_GPS.\r\n");

		xStatus = xQueueReceive(xQueue_Dados_SW, &xReceiveStructure_SW,	xTicksToWait);
		if (xStatus == pdPASS)
			Serial.println("vTask_LCD:	Queue Received: xQueue_Dados_SW\r\n");
		else
			Serial.println("vTask_LCD:	Could not receive from the queue: xQueue_Dados_SW.\r\n");
	//**	***************		**//
	//**	Desenhar Bateria	**//
		tft.fillRect(5, 30, 60, 20, Display_Backround_Color);
		tft.drawRect(5, 30, 60, 20, Display_Text_Color);
		tft.drawRect(65, 35, 3, 10, Display_Text_Color);

		if (adc_percentage < 25){
			tft.fillRect(6, 31, 14, 18, ST77XX_ORANGE);		// 25%
		}
		else if (adc_percentage < 50){
			tft.fillRect(6, 31, 29, 18, ST77XX_GREEN);		// 50%
		}
		else if (adc_percentage < 75){
			tft.fillRect(6, 31, 44, 18, ST77XX_GREEN);		// 75%
		}
		else {
			tft.fillRect(6, 31, 58, 18, ST77XX_GREEN);		//100%
		}
	//**	******** *******	**//
	//**	Escrever n. Sat.	**//
		if(last_sat != xReceiveStructure_GPS.satellite || last_dark_mode != dark_mode){
			tft.setCursor(109, 30);	tft.setTextColor(Display_Backround_Color);	tft.setTextSize(3);		//satellites
			tft.printf("Sat:");		tft.printf("%d",last_sat);
			last_sat = xReceiveStructure_GPS.satellite;
			vTaskDelay(xTicksToWait/10);
		}
		tft.setCursor(109, 30);	tft.setTextColor(Display_Text_Color);		tft.setTextSize(3);		//satellites
		tft.printf("Sat:");		tft.printf("%d",last_sat);
	//**	******** ** ****	**//
	//**	Escrever Data no LCD	**//
		if(last_day != xReceiveStructure_GPS.day || last_dark_mode != dark_mode){
			tft.setCursor(5, 5);	tft.setTextColor(Display_Backround_Color);	tft.setTextSize(3);		//day
			tft.printf("%02d", last_day);
			last_day = xReceiveStructure_GPS.day;
			vTaskDelay(xTicksToWait/10);
		}
		tft.setCursor(5, 5);	tft.setTextColor(Display_Text_Color);		tft.setTextSize(3);		//day
		tft.printf("%02d", last_day);
		vTaskDelay(xTicksToWait/10);
		if(last_month != xReceiveStructure_GPS.month || last_dark_mode != dark_mode){
			tft.setCursor(42, 5);	tft.setTextColor(Display_Backround_Color);	tft.setTextSize(2);		//month
			tft.printf("%02d", last_month);
			last_month = xReceiveStructure_GPS.month;
			vTaskDelay(xTicksToWait/5);
		}
		tft.setCursor(42, 5);	tft.setTextColor(Display_Text_Color);		tft.setTextSize(2);		//month
		tft.printf("%02d", last_month);
		vTaskDelay(xTicksToWait/10);
		if(last_minute != xReceiveStructure_GPS.minute || last_dark_mode != dark_mode){
			tft.setCursor(109, 5);	tft.setTextColor(Display_Backround_Color);	tft.setTextSize(3);		//hour
			tft.printf("%02d", last_hour);										tft.print(":");
			tft.printf("%02d", last_minute);
			last_minute = xReceiveStructure_GPS.minute;
			vTaskDelay(xTicksToWait/10);
		}
		tft.setCursor(109, 5);	tft.setTextColor(Display_Text_Color);		tft.setTextSize(3);		//hour
		tft.printf("%02d", last_hour);										tft.print(":");
		tft.printf("%02d", last_minute);
		vTaskDelay(xTicksToWait/10);
	//**	********************	**//
	//**	Paginas		**//
		if (page == 0){			//page 1
			if (last_page != page){
		//apagar page 4
				tft.setCursor(30, 85);		tft.setTextColor(Display_Backround_Color);	tft.setTextSize(3);		//Def
				tft.print("Def. Roda");

				tft.setCursor(5, 135);		tft.setTextColor(Display_Backround_Color);	tft.setTextSize(9);
				tft.printf("%0.1f", def_size);

				tft.setCursor(212, 135);	tft.setTextColor(Display_Backround_Color);	tft.setTextSize(3);
				tft.print("'");
				tft.setCursor(222, 135);	tft.setTextColor(Display_Backround_Color);	tft.setTextSize(3);
				tft.print("'");
				vTaskDelay(xTicksToWait/10);
		///////////////
				last_page = page;
				vTaskDelay(xTicksToWait/10);
			}
		/*desenhar botoes*/
			//B1
			tft.fillCircle(223, 16, 15, Display_Backround_Color);
			tft.drawCircle(223, 16, 15, ST77XX_RED);
			tft.setCursor(212,9);	tft.setTextColor(ST77XX_RED);	tft.setTextSize(2);
			tft.println("ON");
			//B2
			if (running){
				tft.fillCircle(223, 48, 15, Display_Backround_Color);
				tft.drawCircle(223, 48, 15, ST77XX_GREEN);
				tft.fillTriangle(215, 36, 215, 60, 238, 48, ST77XX_GREEN);
				vTaskDelay(xTicksToWait/10);
			}
			else {
				tft.fillCircle(223, 48, 15, Display_Backround_Color);
				tft.drawCircle(223, 48, 15, ST77XX_GREEN);
				tft.fillRect(213, 38, 7, 20, ST77XX_GREEN);
				tft.fillRect(227, 38, 7, 20, ST77XX_GREEN);
				vTaskDelay(xTicksToWait/10);
			}
			//B3
			tft.fillCircle(223, 80, 15, Display_Backround_Color);
			tft.drawCircle(223, 80, 15, ST77XX_YELLOW);
			tft.fillRect(213, 70, 21, 21, ST77XX_YELLOW);
			//B4
			tft.fillCircle(223, 112, 15, Display_Backround_Color);
			tft.drawCircle(223, 112, 15, ST77XX_CYAN);
			tft.setCursor(215,109);	tft.setTextColor(ST77XX_CYAN);	tft.setTextSize(1);
			tft.println("GPS");	//page 1
			vTaskDelay(xTicksToWait/10);
		/*****************/

			vTaskPrioritySet( xTask_GPS_Handle,	 3);
			vTaskPrioritySet( xTask_HS_Handle,	 2);
			vTaskPrioritySet( xTask_HS_PC_Handle,2);
			vTaskDelay(xTicksToWait/10);

			xSemaphoreTake(xMutex, portMAX_DELAY);
			{
				if (last_velc != xReceiveStructure_GPS.velc){
			/*******pag12*/
					tft.setCursor(10, 60);		tft.setTextColor(Display_Backround_Color);	tft.setTextSize(16);		//velc
					tft.printf("%2.0f", last_velc);
					last_velc = xReceiveStructure_GPS.velc;
					vTaskDelay(xTicksToWait/10);
			/************/
				}
				tft.setCursor(10, 60);		tft.setTextColor(Display_Text_Color);		tft.setTextSize(16);		//velc
				tft.printf("%2.0f", last_velc);
				tft.setCursor(190, 157);	tft.setTextColor(Display_Text_Color);		tft.setTextSize(2);			//km/h
				tft.print("km/h");
				vTaskDelay(xTicksToWait/10);

				if(last_km != xReceiveStructure_GPS.km){
					tft.setCursor(5, 215);		tft.setTextColor(Display_Backround_Color);	tft.setTextSize(3);			//km Trip
					tft.printf("%5.0f",last_km);										//tft.print("km");
					last_km = xReceiveStructure_GPS.km;
					vTaskDelay(xTicksToWait/10);
				}
				tft.setCursor(5, 215);		tft.setTextColor(Display_Text_Color);		tft.setTextSize(3);			//km Trip
				tft.printf("%5.0f",last_km);tft.print("km");
				vTaskDelay(xTicksToWait/10);

				if(last_SW_s != xReceiveStructure_SW.second || last_SW_m != xReceiveStructure_SW.minute || last_SW_h != xReceiveStructure_SW.hour){
					tft.setCursor(140, 220);	tft.setTextColor(Display_Backround_Color);	tft.setTextSize(2);			//SW Trip
					tft.printf("%02d",last_SW_h);											tft.print(":");
					tft.printf("%02d",last_SW_m);											tft.print(":");
					tft.printf("%02d",last_SW_s);
					last_SW_s = xReceiveStructure_SW.second;
					last_SW_m = xReceiveStructure_SW.minute;
					last_SW_h = xReceiveStructure_SW.hour;
					vTaskDelay(xTicksToWait/10);
				}
				tft.setCursor(140, 220);	tft.setTextColor(Display_Text_Color);		tft.setTextSize(2);			//SW Trip
				tft.printf("%02d", last_SW_h);											tft.print(":");
				tft.printf("%02d", last_SW_m);											tft.print(":");
				tft.printf("%02d", last_SW_s);
				vTaskDelay(xTicksToWait/10);

				xStructure_LED_DC_To_Send.dutyCycle_BLUE 	= 0;
				xStructure_LED_DC_To_Send.dutyCycle_GREEN 	= (int) pow(2,resolution) - (4 * last_velc);
				xStructure_LED_DC_To_Send.dutyCycle_RED 	= (int) 4 * last_velc;
				vTaskDelay(xTicksToWait/10);
				xStatus = xQueueSendToBack(xQueue_LEDs,		&xStructure_LED_DC_To_Send, xTicksToWait);
				if( xStatus != pdPASS )
					Serial.println( "vTask_LCD: xStatus : Could not send to the queue: xQueue_LEDs.\r\n" );
				else
					Serial.println("vTask_LCD	xStatus	sent: xQueue_LEDs");
			}
			xSemaphoreGive(xMutex);
		}
		else if (page == 1){			//page 2
			if (last_page != page){
			//apagar page 1
				tft.setCursor(10, 60);		tft.setTextColor(Display_Backround_Color);	tft.setTextSize(16);	//velc
				tft.printf("%2.0f", last_velc);

				tft.setCursor(5, 215);		tft.setTextColor(Display_Backround_Color);	tft.setTextSize(3);		//km Trip
				tft.printf("%5.0f",last_km);
				vTaskDelay(xTicksToWait/10);
			///////////////
				last_page = page;
				vTaskDelay(xTicksToWait/10);
			}
		/*desenhar botoes*/
			//B1
			tft.fillCircle(223, 16, 15, Display_Backround_Color);
			tft.drawCircle(223, 16, 15, ST77XX_RED);
			tft.setCursor(212,9);	tft.setTextColor(ST77XX_RED);	tft.setTextSize(2);
			tft.println("ON");
			//B2
			if (running){
				tft.fillCircle(223, 48, 15, Display_Backround_Color);
				tft.drawCircle(223, 48, 15, ST77XX_GREEN);
				tft.fillTriangle(215, 36, 215, 60, 238, 48, ST77XX_GREEN);
				vTaskDelay(xTicksToWait/10);
			}
			else {
				tft.fillCircle(223, 48, 15, Display_Backround_Color);
				tft.drawCircle(223, 48, 15, ST77XX_GREEN);
				tft.fillRect(213, 38, 7, 20, ST77XX_GREEN);
				tft.fillRect(227, 38, 7, 20, ST77XX_GREEN);
				vTaskDelay(xTicksToWait/10);
			}
			//B3
			tft.fillCircle(223, 80, 15, Display_Backround_Color);
			tft.drawCircle(223, 80, 15, ST77XX_YELLOW);
			tft.fillRect(213, 70, 21, 21, ST77XX_YELLOW);
			//B4
			tft.fillCircle(223, 112, 15, Display_Backround_Color);
			tft.drawCircle(223, 112, 15, ST77XX_CYAN);
			tft.setCursor(213,105);	tft.setTextColor(ST77XX_CYAN);	tft.setTextSize(2);
			tft.println("HS");		//page 2
			vTaskDelay(xTicksToWait/10);
		/*****************/

			vTaskPrioritySet( xTask_GPS_Handle,	2);
			vTaskPrioritySet( xTask_HS_Handle,	3);
			vTaskPrioritySet( xTask_HS_PC_Handle,4);
			vTaskDelay(xTicksToWait/10);

			xSemaphoreTake(xMutex, portMAX_DELAY);
			{
				if(last_velc != xReceiveStructure_HS.velc){
				/*******pag12*/
					tft.setCursor(10, 60);		tft.setTextColor(Display_Backround_Color);	tft.setTextSize(16);		//velc
					tft.printf("%2.0f", last_velc);
					last_velc = xReceiveStructure_HS.velc;
					vTaskDelay(xTicksToWait/10);
				/************/
				}
				tft.setCursor(10, 60);		tft.setTextColor(Display_Text_Color);		tft.setTextSize(16);		//velc
				tft.printf("%2.0f", last_velc);
				tft.setCursor(190, 157);	tft.setTextColor(Display_Text_Color);		tft.setTextSize(2);			//km/h
				tft.print("km/h");
				vTaskDelay(xTicksToWait/10);

				if(last_km != xReceiveStructure_HS.km){
					tft.setCursor(5, 215);		tft.setTextColor(Display_Backround_Color);	tft.setTextSize(3);			//km Trip
					tft.printf("%5.0f",last_km);
					last_km = xReceiveStructure_HS.km;
					vTaskDelay(xTicksToWait/10);
				}
				tft.setCursor(5, 215);		tft.setTextColor(Display_Text_Color);		tft.setTextSize(3);			//km Trip
				tft.printf("%5.0f",last_km);tft.print("km");
				vTaskDelay(xTicksToWait/10);

				if(last_SW_s != xReceiveStructure_SW.second || last_SW_m != xReceiveStructure_SW.minute || last_SW_h != xReceiveStructure_SW.hour){
					tft.setCursor(140, 220);	tft.setTextColor(Display_Backround_Color);	tft.setTextSize(2);			//SW Trip
					tft.printf("%02d",last_SW_h);											tft.print(":");
					tft.printf("%02d",last_SW_m);											tft.print(":");
					tft.printf("%02d",last_SW_s);
					last_SW_s = xReceiveStructure_SW.second;
					last_SW_m = xReceiveStructure_SW.minute;
					last_SW_h = xReceiveStructure_SW.hour;
					vTaskDelay(xTicksToWait/10);
				}
				tft.setCursor(140, 220);	tft.setTextColor(Display_Text_Color);		tft.setTextSize(2);			//SW Trip
				tft.printf("%02d", last_SW_h);											tft.print(":");
				tft.printf("%02d", last_SW_m);											tft.print(":");
				tft.printf("%02d", last_SW_s);
				vTaskDelay(xTicksToWait/10);

				xStructure_LED_DC_To_Send.dutyCycle_BLUE 	= 0;
				xStructure_LED_DC_To_Send.dutyCycle_GREEN 	= (int) pow(2,resolution) - (4 * last_velc);
				xStructure_LED_DC_To_Send.dutyCycle_RED 	= (int) 4 * last_velc;
				vTaskDelay(xTicksToWait/10);
				xStatus = xQueueSendToBack(xQueue_LEDs,		&xStructure_LED_DC_To_Send, xTicksToWait);
				if( xStatus != pdPASS )
					Serial.println( "vTask_LCD: xStatus : Could not send to the queue: xQueue_LEDs.\r\n" );
				else
					Serial.println("vTask_LCD	xStatus	sent: xQueue_LEDs");
			}
			xSemaphoreGive(xMutex);
		}
		else if (page == 2){			//page 3
		/*desenhar botoes*/
			//B1
			tft.fillCircle(223, 16, 15, Display_Backround_Color);
			tft.drawCircle(223, 16, 15, ST77XX_RED);
			tft.setCursor(212,9);	tft.setTextColor(ST77XX_RED);	tft.setTextSize(2);
			tft.println("ON");
			//B2
			if (running){
				tft.fillCircle(223, 48, 15, Display_Backround_Color);
				tft.drawCircle(223, 48, 15, ST77XX_GREEN);
				tft.fillTriangle(215, 36, 215, 60, 238, 48, ST77XX_GREEN);
				vTaskDelay(xTicksToWait/10);
			}
			else {
				tft.fillCircle(223, 48, 15, Display_Backround_Color);
				tft.drawCircle(223, 48, 15, ST77XX_GREEN);
				tft.fillRect(213, 38, 7, 20, ST77XX_GREEN);
				tft.fillRect(227, 38, 7, 20, ST77XX_GREEN);
				vTaskDelay(xTicksToWait/10);
			}
			//B3
			tft.fillCircle(223, 80, 15, Display_Backround_Color);
			tft.drawCircle(223, 80, 15, ST77XX_YELLOW);
			tft.fillRect(213, 70, 21, 21, ST77XX_YELLOW);
			//B4
			tft.fillCircle(223, 112, 15, Display_Backround_Color);
			tft.drawCircle(223, 112, 15, ST77XX_CYAN);
			tft.setCursor(215,109);	tft.setTextColor(ST77XX_CYAN);	tft.setTextSize(1);
			tft.println("Tab");		//page 3
			vTaskDelay(xTicksToWait/10);
		/*****************/
			if (last_page != page){
			//apagar page 2
				tft.setCursor(10, 60);		tft.setTextColor(Display_Backround_Color);	tft.setTextSize(16);	//velc
				tft.printf("%2.0f", last_velc);
				tft.setCursor(190, 157);	tft.setTextColor(Display_Backround_Color);	tft.setTextSize(2);		//km/h
				tft.print("km/h");

				tft.setCursor(5, 215);		tft.setTextColor(Display_Backround_Color);	tft.setTextSize(3);		//km Trip
				tft.printf("%5.0f",last_km);											tft.print("km");

				tft.setCursor(140, 220);	tft.setTextColor(Display_Backround_Color);	tft.setTextSize(2);		//SW Trip
				tft.printf("%02d",last_SW_h);											tft.print(":");
				tft.printf("%02d",last_SW_m);											tft.print(":");
				tft.printf("%02d",last_SW_s);
				vTaskDelay(xTicksToWait/10);
			///////////////
			/*desenhar a tabela*/
				tft.setCursor(47, 85);			tft.setTextColor(Display_Text_Color);	tft.setTextSize(3);		//Tab Top
				tft.print("Trip");
				tft.setCursor(146, 85);			tft.setTextColor(Display_Text_Color);	tft.setTextSize(3);		//Tab Top
				tft.print("Odo");

				tft.setCursor(1, tab_SW_y);		tft.setTextColor(Display_Text_Color);	tft.setTextSize(2);		//Tab SW
				tft.print("SW");

				tft.setCursor(1, tab_GPS_y);	tft.setTextColor(Display_Text_Color);	tft.setTextSize(2);		//Tab GPS
				tft.print("GPS");

				tft.setCursor(km_x, tab_GPS_y);	tft.setTextColor(Display_Text_Color);	tft.setTextSize(2);		//Tab GPS
				tft.print("km");

				tft.setCursor(1, tab_HS_y);		tft.setTextColor(Display_Text_Color);	tft.setTextSize(2);		//Tab HS
				tft.print("HS");

				tft.setCursor(km_x, tab_HS_y);	tft.setTextColor(Display_Text_Color);	tft.setTextSize(2);		//Tab HS
				tft.print("km");
			/*******************/

				tft.setCursor(66, tab_SW_y);	tft.setTextColor(Display_Text_Color);	tft.setTextSize(2);
				tft.print(":");

				tft.setCursor(92, tab_SW_y);	tft.setTextColor(Display_Text_Color);	tft.setTextSize(2);
				tft.print(":");

				tft.setCursor(156, tab_SW_y);	tft.setTextColor(Display_Text_Color);	tft.setTextSize(2);
				tft.print(":");

				tft.setCursor(182, tab_SW_y);	tft.setTextColor(Display_Text_Color);	tft.setTextSize(2);
				tft.print(":");

				last_page = page;
				vTaskDelay(xTicksToWait/10);
			}
		/*******pag3*/
			if(last_tab_SW_h_trip != xReceiveStructure_SW.hour){
				tft.setCursor(47, tab_SW_y);	tft.setTextColor(Display_Backround_Color);	tft.setTextSize(2);		//Tab SW_Trip
				tft.printf("%02d",last_tab_SW_h_trip);
				last_tab_SW_h_trip = xReceiveStructure_SW.hour;
				vTaskDelay(xTicksToWait/10);
			}
			tft.setCursor(47, tab_SW_y);	tft.setTextColor(Display_Text_Color);		tft.setTextSize(2);		//Tab SW_Trip
			tft.printf("%02d",last_tab_SW_h_trip);
			vTaskDelay(xTicksToWait/10);

			if(last_tab_SW_m_trip != xReceiveStructure_SW.minute){
				tft.setCursor(73, tab_SW_y);	tft.setTextColor(Display_Backround_Color);	tft.setTextSize(2);
				tft.printf("%02d",last_tab_SW_m_trip);
				last_tab_SW_m_trip = xReceiveStructure_SW.minute;
				vTaskDelay(xTicksToWait/10);
			}
			tft.setCursor(73, tab_SW_y);	tft.setTextColor(Display_Text_Color);		tft.setTextSize(2);
			tft.printf("%02d",last_tab_SW_m_trip);
			vTaskDelay(xTicksToWait/10);

			if(last_tab_SW_s_trip != xReceiveStructure_SW.second){
				tft.setCursor(99, tab_SW_y);	tft.setTextColor(Display_Backround_Color);	tft.setTextSize(2);
				tft.printf("%02d",last_tab_SW_s_trip);
				last_tab_SW_s_trip = xReceiveStructure_SW.second;
				vTaskDelay(xTicksToWait/10);
			}
			tft.setCursor(99, tab_SW_y);	tft.setTextColor(Display_Text_Color);		tft.setTextSize(2);
			tft.printf("%02d",last_tab_SW_s_trip);
			vTaskDelay(xTicksToWait/10);

			if(last_tab_SW_h_odo != xReceiveStructure_SW.hour_odo){
				tft.setCursor(137, tab_SW_y);	tft.setTextColor(Display_Backround_Color);	tft.setTextSize(2);		//Tab SW_Odo
				tft.printf("%02d",last_tab_SW_h_odo);
				last_tab_SW_h_odo = xReceiveStructure_SW.hour_odo;
				vTaskDelay(xTicksToWait/10);
			}
			tft.setCursor(137, tab_SW_y);	tft.setTextColor(Display_Text_Color);		tft.setTextSize(2);		//Tab SW_Odo
			tft.printf("%02d",last_tab_SW_h_odo);
			vTaskDelay(xTicksToWait/10);

			if(last_tab_SW_m_odo != xReceiveStructure_SW.minute_odo){
				tft.setCursor(163, tab_SW_y);	tft.setTextColor(Display_Backround_Color);	tft.setTextSize(2);
				tft.printf("%02d",last_tab_SW_m_odo);
				last_tab_SW_m_odo = xReceiveStructure_SW.minute_odo;
				vTaskDelay(xTicksToWait/10);
			}
			tft.setCursor(163, tab_SW_y);	tft.setTextColor(Display_Text_Color);		tft.setTextSize(2);
			tft.printf("%02d",last_tab_SW_m_odo);
			vTaskDelay(xTicksToWait/10);

			if(last_tab_SW_s_odo != xReceiveStructure_SW.second_odo){
				tft.setCursor(189, tab_SW_y);	tft.setTextColor(Display_Backround_Color);	tft.setTextSize(2);
				tft.printf("%02d",last_tab_SW_s_odo);
				last_tab_SW_s_odo = xReceiveStructure_SW.second_odo;
				vTaskDelay(xTicksToWait/10);
			}
			tft.setCursor(189, tab_SW_y);	tft.setTextColor(Display_Text_Color);		tft.setTextSize(2);
			tft.printf("%02d",last_tab_SW_s_odo);
			vTaskDelay(xTicksToWait/10);

			if(last_tab_GPS_km_trip != xReceiveStructure_GPS.km){
				tft.setCursor(tab_Trip_x, tab_GPS_y);	tft.setTextColor(Display_Backround_Color);	tft.setTextSize(2);	//Tab GPS_Trip
				tft.printf("%5.0f",last_tab_GPS_km_trip);
				last_tab_GPS_km_trip = xReceiveStructure_GPS.km;
				vTaskDelay(xTicksToWait/10);
			}
			tft.setCursor(tab_Trip_x, tab_GPS_y);	tft.setTextColor(Display_Text_Color);		tft.setTextSize(2);	//Tab GPS_Trip
			tft.printf("%5.0f",last_tab_GPS_km_trip);
			vTaskDelay(xTicksToWait/10);

			if(last_tab_GPS_km_odo != xReceiveStructure_GPS.km_odo){
				tft.setCursor(tab_Odo_x, tab_GPS_y);	tft.setTextColor(Display_Backround_Color);	tft.setTextSize(2);	//Tab GPS_Odo
				tft.printf("%06.0f",last_tab_GPS_km_odo);
				last_tab_GPS_km_odo = xReceiveStructure_GPS.km_odo;
				vTaskDelay(xTicksToWait/10);
			}
			tft.setCursor(tab_Odo_x, tab_GPS_y);	tft.setTextColor(Display_Text_Color);		tft.setTextSize(2);	//Tab GPS_Odo
			tft.printf("%06.0f",last_tab_GPS_km_odo);
			vTaskDelay(xTicksToWait/10);

			if(last_tab_HS_km_trip != xReceiveStructure_HS.km){
				tft.setCursor(tab_Trip_x, tab_HS_y);	tft.setTextColor(Display_Backround_Color);	tft.setTextSize(2);	//Tab HS_Trip
				tft.printf("%5.0f",last_tab_HS_km_trip);
				last_tab_HS_km_trip = xReceiveStructure_HS.km;
				vTaskDelay(xTicksToWait/10);
			}
			tft.setCursor(tab_Trip_x, tab_HS_y);	tft.setTextColor(Display_Text_Color);		tft.setTextSize(2);	//Tab HS_Trip
			tft.printf("%5.0f",last_tab_HS_km_trip);
			vTaskDelay(xTicksToWait/10);

			if(last_tab_HS_km_odo != xReceiveStructure_HS.km_odo){
				tft.setCursor(tab_Odo_x, tab_HS_y);	tft.setTextColor(Display_Backround_Color);		tft.setTextSize(2);	//Tab HS_Odo
				tft.printf("%06.0f",last_tab_HS_km_odo);
				last_tab_HS_km_odo = xReceiveStructure_HS.km_odo;
				vTaskDelay(xTicksToWait/10);
			}
			tft.setCursor(tab_Odo_x, tab_HS_y);	tft.setTextColor(Display_Text_Color);			tft.setTextSize(2);	//Tab HS_Odo
			tft.printf("%06.0f",last_tab_HS_km_odo);
		/***********/
			vTaskDelay(xTicksToWait/10);
		}
		else if (page == 3){			//page 4
			if (last_page != page){
			//apagar page 3 - tabela
				tft.setCursor(47, 85);			tft.setTextColor(Display_Backround_Color);	tft.setTextSize(3);	//Tab Top
				tft.print("Trip");
				tft.setCursor(146, 85);			tft.setTextColor(Display_Backround_Color);	tft.setTextSize(3);	//Tab Top
				tft.print("Odo");

				tft.setCursor(1, tab_SW_y);		tft.setTextColor(Display_Backround_Color);	tft.setTextSize(2);	//Tab SW
				tft.print("SW");

				tft.setCursor(1, tab_GPS_y);	tft.setTextColor(Display_Backround_Color);	tft.setTextSize(2);	//Tab GPS
				tft.print("GPS");

				tft.setCursor(km_x, tab_GPS_y);	tft.setTextColor(Display_Backround_Color);	tft.setTextSize(2);	//Tab GPS
				tft.print("km");

				tft.setCursor(1, tab_HS_y);		tft.setTextColor(Display_Backround_Color);	tft.setTextSize(2);	//Tab HS
				tft.print("HS");

				tft.setCursor(km_x, tab_HS_y);	tft.setTextColor(Display_Backround_Color);	tft.setTextSize(2);	//Tab HS
				tft.print("km");
				vTaskDelay(xTicksToWait/10);

				tft.setCursor(47, tab_SW_y);	tft.setTextColor(Display_Backround_Color);	tft.setTextSize(2);	//Tab SW_Trip
				tft.printf("%02d",last_tab_SW_h_trip);
				tft.setCursor(66, tab_SW_y);	tft.setTextColor(Display_Backround_Color);	tft.setTextSize(2);
				tft.print(":");

				tft.setCursor(73, tab_SW_y);	tft.setTextColor(Display_Backround_Color);	tft.setTextSize(2);
				tft.printf("%02d",last_tab_SW_m_trip);
				tft.setCursor(92, tab_SW_y);	tft.setTextColor(Display_Backround_Color);	tft.setTextSize(2);
				tft.print(":");

				tft.setCursor(99, tab_SW_y);	tft.setTextColor(Display_Backround_Color);	tft.setTextSize(2);
				tft.printf("%02d",last_tab_SW_s_trip);

				tft.setCursor(137, tab_SW_y);	tft.setTextColor(Display_Backround_Color);	tft.setTextSize(2);	//Tab SW_Odo
				tft.printf("%02d",last_tab_SW_h_odo);
				tft.setCursor(156, tab_SW_y);	tft.setTextColor(Display_Backround_Color);	tft.setTextSize(2);
				tft.print(":");

				tft.setCursor(163, tab_SW_y);	tft.setTextColor(Display_Backround_Color);	tft.setTextSize(2);
				tft.printf("%02d",last_tab_SW_m_odo);
				tft.setCursor(182, tab_SW_y);	tft.setTextColor(Display_Backround_Color);	tft.setTextSize(2);
				tft.print(":");

				tft.setCursor(189, tab_SW_y);	tft.setTextColor(Display_Backround_Color);	tft.setTextSize(2);
				tft.printf("%02d",last_tab_SW_s_odo);

				tft.setCursor(tab_Trip_x, tab_GPS_y);	tft.setTextColor(Display_Backround_Color);	tft.setTextSize(2);	//Tab GPS_Trip
				tft.printf("%5.0f",last_tab_GPS_km_trip);

				tft.setCursor(tab_Odo_x, tab_GPS_y);	tft.setTextColor(Display_Backround_Color);	tft.setTextSize(2);	//Tab GPS_Trip
				tft.printf("%06.0f",last_tab_GPS_km_odo);

				tft.setCursor(tab_Trip_x, tab_HS_y);	tft.setTextColor(Display_Backround_Color);	tft.setTextSize(2);	//Tab HS_Trip
				tft.printf("%5.0f",last_tab_HS_km_trip);
				tft.setCursor(tab_Odo_x, tab_HS_y);		tft.setTextColor(Display_Backround_Color);	tft.setTextSize(2);	//Tab HS_Odo
				tft.printf("%06.0f",last_tab_HS_km_odo);
				vTaskDelay(xTicksToWait/10);
			///////////////
	/*******pag4*/
				tft.setCursor(30, 85);		tft.setTextColor(Display_Text_Color);	tft.setTextSize(3);		//Def
				tft.print("Def. Roda");

				tft.setCursor(212, 135);	tft.setTextColor(Display_Text_Color);	tft.setTextSize(3);
				tft.print("'");
				tft.setCursor(222, 135);	tft.setTextColor(Display_Text_Color);	tft.setTextSize(3);
				tft.print("'");

				tft.setCursor(5, 135);		tft.setTextColor(Display_Text_Color);	tft.setTextSize(9);
				tft.printf("%0.1f", def_size);
				vTaskDelay(xTicksToWait/10);

				last_page = page;
				vTaskDelay(xTicksToWait/10);
			}
			if (last_dark_mode != dark_mode){
				tft.setCursor(30, 85);		tft.setTextColor(Display_Text_Color);	tft.setTextSize(3);		//Def
				tft.print("Def. Roda");

				tft.setCursor(212, 135);	tft.setTextColor(Display_Text_Color);	tft.setTextSize(3);
				tft.print("'");
				tft.setCursor(222, 135);	tft.setTextColor(Display_Text_Color);	tft.setTextSize(3);
				tft.print("'");

				tft.setCursor(5, 135);		tft.setTextColor(Display_Text_Color);	tft.setTextSize(9);
				tft.printf("%0.1f", def_size);
				vTaskDelay(xTicksToWait/10);
				last_dark_mode = dark_mode;

			}
		/*desenhar botoes*/
			//B1
			tft.fillCircle(223, 16, 15, Display_Backround_Color);
			tft.drawCircle(223, 16, 15, ST77XX_RED);
			tft.setCursor(212,9);	tft.setTextColor(ST77XX_RED);		tft.setTextSize(2);
			tft.println("DM");
			//B2	//drawCircle(int16_t x0, int16_t y0, int16_t r, uint16_t color);
			tft.fillCircle(223, 48, 15, Display_Backround_Color);
			tft.drawCircle(223, 48, 15, ST77XX_GREEN);
			tft.setCursor(210,	31);	tft.setTextColor(ST77XX_GREEN);	tft.setTextSize(5);
			tft.println("+");
			vTaskDelay(xTicksToWait/10);
			//B3
			tft.fillCircle(223, 80, 15, Display_Backround_Color);
			tft.drawCircle(223, 80, 15, ST77XX_YELLOW);
			tft.setCursor(210,	63);	tft.setTextColor(ST77XX_YELLOW);tft.setTextSize(5);
			tft.println("-");
			vTaskDelay(xTicksToWait/10);
			//B4
			tft.fillCircle(223, 112, 15, Display_Backround_Color);
			tft.drawCircle(223, 112, 15, ST77XX_CYAN);
			tft.setCursor(215,109);		tft.setTextColor(ST77XX_CYAN);	tft.setTextSize(1);
			tft.println("Def");		//page 4
			vTaskDelay(xTicksToWait/10);
		/*****************/

			if(last_size_def != def_size){
				tft.setCursor(5, 135);	tft.setTextColor(Display_Backround_Color);	tft.setTextSize(9);
				tft.printf("%0.1f",last_size_def);
				last_size_def = def_size;
				vTaskDelay(xTicksToWait/10);
			}
			tft.setCursor(5, 135);	tft.setTextColor(Display_Text_Color);		tft.setTextSize(9);
			tft.printf("%0.1f",last_size_def);
			vTaskDelay(xTicksToWait/10);
	/************/
		}
	//**	*******		**//

		count++;
		Serial.print("vTask_LCD	count");
		Serial.println(count);
		Serial.flush();
		/* We want this task to execute exactly every 250 milliseconds.  As per
		 the vTaskDelay() function, time is measured in ticks, and the
		 portTICK_PERIOD_MS constant is used to convert this to milliseconds.
		 xLastWakeTime is automatically updated within vTaskDelayUntil() so does not
		 have to be updated by this task code. */
		vTaskDelayUntil(&xLastWakeTime, 10*xTicksToWait);	//1s
	}
}

static void vTask_LEDs(void *pvParameters) {
	TickType_t xLastWakeTime;

	portBASE_TYPE xStatus;
	const TickType_t xTicksToWait = 100 / portTICK_PERIOD_MS;
	xLEDs_DutyCycle xReceiveStructure;

	uxPriority_LEDs = uxTaskPriorityGet(NULL);
	Serial.print("vTask_LEDs		Priority: ");		Serial.println(uxPriority_LEDs);

//	ledcSetup(ledChannel, freq, resolution);
//	ledcAttachPin(LED_PIN, ledChannel);

    // configure LED PWM functionalitites
	ledcSetup(REDChannel,	FREQ, resolution);
	ledcSetup(GREENChannel,	FREQ, resolution);
	ledcSetup(BLUEChannel,	FREQ, resolution);
	vTaskDelay(xTicksToWait/10);
	// attach the channel to the GPIO to be controlled
	ledcAttachPin(LEDPinR, REDChannel);
	ledcAttachPin(LEDPinG, GREENChannel);
	ledcAttachPin(LEDPinB, BLUEChannel);
	vTaskDelay(xTicksToWait/10);

	/* The xLastWakeTime variable needs to be initialized with the current tick
	 count.  Note that this is the only time we access this variable.  From this
	 point on xLastWakeTime is managed automatically by the vTaskDelayUntil()
	 API function. */
	xLastWakeTime = xTaskGetTickCount();

	for (;;) {
		uxPriority_LEDs = uxTaskPriorityGet(NULL);
		Serial.print("vTask_LEDs	for (;;)	Priority: ");		Serial.println(uxPriority_LEDs);

		xStatus = xQueueReceive(xQueue_LEDs, &xReceiveStructure, portMAX_DELAY);
		if (xStatus == pdPASS) {
			Serial.println("vTask_LEDs:	Queue Received: xQueue_LEDs\r\n");

			Serial.print("vTask_LEDs	dutyCycle_RED: ");		Serial.println(xReceiveStructure.dutyCycle_RED);
			Serial.print("vTask_LEDs	dutyCycle_GREEN: ");	Serial.println(xReceiveStructure.dutyCycle_GREEN);
			Serial.print("vTask_LEDs	dutyCycle_BLUE: ");		Serial.println(xReceiveStructure.dutyCycle_BLUE);
			ledcWrite(REDChannel,	xReceiveStructure.dutyCycle_RED);
			ledcWrite(GREENChannel,	xReceiveStructure.dutyCycle_GREEN);
			ledcWrite(BLUEChannel,	xReceiveStructure.dutyCycle_BLUE);
			vTaskDelay(xTicksToWait/10);
		}
		else
			Serial.println("vTask_LEDs:	Could not receive from the queue: xQueue_LEDs.\r\n");

		vTaskDelayUntil(&xLastWakeTime, xTicksToWait);	//0.1s
	}
}

//------------------------------------------------------------------------------
/* Idle hook functions MUST be called vApplicationIdleHook(), take no parameters,
 and return void. */
//extern "C"{ // FreeRTOS expects C linkage
bool my_vApplicationIdleHook(void) {
	/* This hook function does nothing but increment a counter. */
	ulIdleCycleCount++;
	return true;
}
//}
//------------------------------------------------------------------------------
// The loop function is called in an endless loop
void loop()
{
//Add your repeated code here
	vTaskDelete( NULL);
}
