/*
 * app.c
 *
 *  Created on: Dec 13, 2026
 *      Author: thiago
 */

#include "app.h"

#define PRIORIDAD_BAJA	((uint32_t) 1)
#define PRIORIDAD_MEDIA	((uint32_t) 2)
#define PRIORIDAD_ALTA	((uint32_t) 3)

#define STACK_INIT_CTE     	((uint16_t) 4)
#define STACK_MAX30102_CTE 	((uint16_t) 4)
#define STACK_EMG_CTE     	((uint16_t) 2)
#define STACK_DISPLAY_CTE	((uint16_t) 8)

// --- Defines para ILI9341 ---
// Coordenadas del marco pincipal
#define MARCO_X	((uint32_t) 225)
#define MARCO_CABECERA_Y 	((uint32_t) 28)
#define MARCO_HR_Y			((uint32_t) 125)
#define MARCO_Ox_Y			((uint32_t) 215)
#define MARCO_SENALES_Y		((uint32_t) 134)

// Coordenadas del marco de la señal temporal

#define TIME_EJE_X_MIN		((uint32_t) 2)
#define TIME_EJE_X_MAX 		((uint32_t) 221)
#define TIME_EJE_Y_MIN		((uint32_t) 39)
#define TIME_EJE_Y_MAX		((uint32_t) 128)
#define TIME_MARCO_ALTURA	((uint32_t) 95)

// Coordenadas del marco de la señal en frecuencia
#define FFT_EJE_X_MIN		((uint32_t) 2)
#define FFT_EJE_X_MAX 		((uint32_t) 221)
#define FFT_EJE_Y_MIN		((uint32_t) 147)
#define FFT_EJE_Y_MAX		((uint32_t) 231)
#define FFT_MARCO_ALTURA	((uint32_t) 85)
#define FFT_EJE_X_CENTRO    ((FFT_EJE_X_MIN + FFT_EJE_X_MAX) / 2) // x = 111
#define FFT_BINS_LADO       ((uint32_t) 32) // 32 bins a la derecha y 32 a la izquierda

#define CANTIDAD_PUNTOS	((uint32_t) 128)
#define	DAC_12B			((uint32_t) 4095)	// DAC de 12 bits 4095 puntos

// --- MACROS para ILI9341 ---
#define TIME_X_SCALE(i)  (TIME_EJE_X_MIN + (((i) * (TIME_EJE_X_MAX - TIME_EJE_X_MIN)) / (CANTIDAD_PUNTOS - 1)))
#define TIME_Y_SCALE(v)  (TIME_EJE_Y_MAX - (((v) * (TIME_EJE_Y_MAX - TIME_EJE_Y_MIN)) / DAC_12B))

// --- Defines para MAX30102 ---
#define MAX_SAMPLES		((uint8_t) 32)
#define PPG_FS_HZ		((uint8_t) 25) // Frecuencia en la que toma los datos el sensor

#define PPG_FIR_TAPS 	((uint8_t) 51)
#define PPG_BLOCK_SIZE 	((uint32_t) 1)
#define WINDOW_SIZE		((uint32_t) 50)

// Histeresis de umbral
#define IR_FINGER_ON		((uint32_t) 50000)
#define IR_FINGER_OFF		((uint32_t) 35000)
#define FINGER_OFF_TIMEOUT	((uint32_t) 15)

typedef struct {
    uint8_t bpm;            // Frecuencia cardíaca redondeada al entero más cercano
    uint8_t spo2;           // Saturación de oxígeno redondeada (%)
    uint8_t dedo_detectado; // 1 = dedo apoyado, 0 = sin dedo
} Datos_MAX;

// --- Defines para el ADC (muestreo señal EMG)
#define MUESTRAS_EMG	((uint32_t) 128)

// Declaracion de las tareas
static void vTaskInit(void *pvParameters);
static void vTaskMAX30102(void *pvParameters);
static void vTaskEMG(void *pvParameters);
static void vTaskDisplay(void *pvParameters);

// Declaracion de funciones
void Ploteo_Senal_Temp(uint32_t *vector_señal, ili9341_color_t color_trazo);
void Ploteo_FFT(uint32_t *vector_señal, ili9341_color_t color_trazo);
void Actualizar_MAX30102(uint8_t BPM ,uint8_t SpO2 ,uint8_t state);
void UI_Dibujar_Marco(void);

SemaphoreHandle_t Semaphore_ADC;
QueueHandle_t Valores_MAX30102, Valores_ADC;

ili9341_t *lcd;
arm_rfft_fast_instance_f32 fft_handler;

// Declaraciones para el Filtro pasabanda
arm_fir_instance_f32 S_fir_red;
arm_fir_instance_f32 S_fir_ir;
float32_t fir_state_red[PPG_FIR_TAPS + PPG_BLOCK_SIZE - 1];
float32_t fir_state_ir[PPG_FIR_TAPS + PPG_BLOCK_SIZE - 1];
const float32_t fir_ppg_coeffs[51] = {
		-0.000000f,  -0.001076f,  -0.001508f,  -0.000802f,   0.000599f,
	     0.000971f,  -0.001495f,  -0.006352f,  -0.010041f,  -0.008717f,
	    -0.003068f,   0.000162f,  -0.006463f,  -0.022335f,  -0.035892f,
	    -0.033421f,  -0.013971f,   0.004318f,  -0.003258f,  -0.043347f,
	    -0.089380f,  -0.094004f,  -0.024935f,   0.102942f,   0.228086f,
	     0.280066f,   0.228086f,   0.102942f,  -0.024935f,  -0.094004f,
	    -0.089380f,  -0.043347f,  -0.003258f,   0.004318f,  -0.013971f,
	    -0.033421f,  -0.035892f,  -0.022335f,  -0.006463f,   0.000162f,
	    -0.003068f,  -0.008717f,  -0.010041f,  -0.006352f,  -0.001495f,
	     0.000971f,   0.000599f,  -0.000802f,  -0.001508f,  -0.001076f,
	    -0.000000f
};

void app_init(void)
{
	xTaskCreate(vTaskInit, "Tarea encargada de la inicializacion", configMINIMAL_STACK_SIZE * STACK_INIT_CTE, NULL, tskIDLE_PRIORITY + PRIORIDAD_ALTA, NULL);

	Semaphore_ADC = xSemaphoreCreateBinary();
	xSemaphoreTake(Semaphore_ADC,0);

	Valores_MAX30102 = xQueueCreate(1, sizeof(Datos_MAX));
	Valores_ADC = xQueueCreate(1, sizeof(uint32_t) * MUESTRAS_EMG);
}

void vTaskInit (void *pvParameters)
{
	// Inicializacion del display ILI9341
	lcd = ili9341_new(
	      &hspi2,
		  D_RESET_GPIO_Port, D_RESET_Pin,
		  D_CS_GPIO_Port,    D_CS_Pin,
		  D_DC_RS_GPIO_Port, D_DC_RS_Pin,
	      isoLandscape
	  );

	UI_Dibujar_Marco();

	arm_rfft_fast_init_f32(&fft_handler, CANTIDAD_PUNTOS);

	// Inicializacion del sensor MAX30102

	MAX30102_Init(&hi2c1, MAX30102_MODE_CONF_SpO2);

	arm_fir_init_f32(&S_fir_red, PPG_FIR_TAPS, (float32_t *)fir_ppg_coeffs, fir_state_red, 1);
	arm_fir_init_f32(&S_fir_ir, PPG_FIR_TAPS, (float32_t *)fir_ppg_coeffs, fir_state_ir, 1);

	xTaskCreate(vTaskMAX30102, "Tarea que se encarga del sensor MAX30102", configMINIMAL_STACK_SIZE * STACK_MAX30102_CTE, NULL, tskIDLE_PRIORITY + PRIORIDAD_ALTA, NULL);
	xTaskCreate(vTaskEMG, "Tarea que se encarga de medir la señal EMG", configMINIMAL_STACK_SIZE * STACK_EMG_CTE, NULL, tskIDLE_PRIORITY + PRIORIDAD_MEDIA, NULL);
	xTaskCreate(vTaskDisplay, "Tarea que se encarga del display", configMINIMAL_STACK_SIZE * STACK_DISPLAY_CTE, NULL, tskIDLE_PRIORITY + PRIORIDAD_BAJA, NULL);

	vTaskDelete(NULL);
}

void vTaskMAX30102(void *pvParameters)
{
	Datos_MAX valores;
	float32_t BPM = 0, SpO2 = 0;
	uint32_t red_buff[32];
	uint32_t ir_buff[32];
	uint8_t muestras_leidas;
	MAX30102_Status_t sensor_status = MAX30102_ERR_I2C;

	float32_t in_red, ac_red, dc_red;
	float32_t in_ir, ac_ir, dc_ir;

	// Buffer circular DC
	uint32_t dc_buff_red[WINDOW_SIZE] = {0};
	uint32_t dc_buff_ir	[WINDOW_SIZE] = {0};
	uint32_t sum_dc_red = 0, sum_dc_ir = 0;
	uint32_t dc_idx = 0;

	// Deteccion de picos para BPM
	float32_t ac_ir_prev2 = 0.0f, ac_ir_prev1 = 0.0f;
	uint32_t muestras_desde_pico = 0;

	// Acumulador de RMS para el calculo de SpO2
	float32_t sum_sq_red = 0.0f, sum_sq_ir = 0.0f;
	uint32_t win_count = 0;

	// Histeresis de umbral
	uint32_t dedo_detectado = 0;
	uint32_t sin_dedo_count = 0;

	while(1)
	{
		sensor_status = MAX30102_Read_SpO2_FIFO(&hi2c1, red_buff, ir_buff, 32, &muestras_leidas);

		if (sensor_status == MAX30102_OK && muestras_leidas > 0)
		{
			for (uint8_t i = 0; i < muestras_leidas; i++)
			{
				if (dedo_detectado == 0)
				{
					// Estado SIN DEDO: se espera que se apoye firme (> 50000)
					if (ir_buff[i] > IR_FINGER_ON)
					{
						dedo_detectado = 1;
						sin_dedo_count = 0;
					}
				}
				else
				{
					// Estado CON DEDO: se tolera micro-movimientos hasta 35000 durante 600 ms
					if (ir_buff[i] < IR_FINGER_OFF)
					{
						sin_dedo_count++;
						if (sin_dedo_count >= FINGER_OFF_TIMEOUT)
						{
							// El dedo fue efectivamente retirado, se lipian todos los valores
							dedo_detectado = 0;
							sin_dedo_count = 0;

							BPM = 0.0f;
							SpO2 = 0.0f;

							// Reinicio del historial del filtro FIR
							memset(fir_state_red, 0, sizeof(fir_state_red));
							memset(fir_state_ir,  0, sizeof(fir_state_ir));

							// Reinicio del buffer DC
							memset(dc_buff_red,   0, sizeof(dc_buff_red));
							memset(dc_buff_ir,    0, sizeof(dc_buff_ir));
							sum_dc_red = 0;
							sum_dc_ir  = 0;
							dc_idx     = 0;
							dc_red     = 0.0f;
							dc_ir      = 0.0f;

							// Reinicio de las variables para detectar los picos y calculo de la ventana RMS
							ac_ir_prev1 = 0.0f;
							ac_ir_prev2 = 0.0f;
							muestras_desde_pico = 0;
							sum_sq_red = 0.0f;
							sum_sq_ir  = 0.0f;
							win_count  = 0;
						}
					}
					else
					{
						// El dedo esta apoyado
						sin_dedo_count = 0;

						// --- Paso el dato leido por en sensor al filtro FIR para obtener la componente AC de la señal ---
						in_red = (float32_t) red_buff[i];
						in_ir = (float32_t) ir_buff[i];

						arm_fir_f32(&S_fir_red, &in_red, &ac_red, 1);
						arm_fir_f32(&S_fir_ir, &in_ir, &ac_ir, 1);

						// --- Calculo la componente DC de la señal ---

						sum_dc_red -= dc_buff_red[dc_idx];
						sum_dc_ir -= dc_buff_ir[dc_idx];

						dc_buff_red[dc_idx] = red_buff[i];
						dc_buff_ir[dc_idx] = ir_buff[i];

						sum_dc_red += dc_buff_red[dc_idx];
						sum_dc_ir += dc_buff_ir[dc_idx];

						dc_red = ((float32_t) sum_dc_red) / (50.0f);
						dc_ir = ((float32_t) sum_dc_ir) / (50.0f);

						dc_idx = (dc_idx + 1) % WINDOW_SIZE;

						// --- Deteccion de picos para BPM ---
						muestras_desde_pico++;

						if(ac_ir_prev1 > ac_ir_prev2 && ac_ir_prev1 >= ac_ir && ac_ir_prev1 > 150.0f && muestras_desde_pico >= 12)
						{
							float32_t bpm_inst = (60.0f * ((float32_t) PPG_FS_HZ))/((float32_t) muestras_desde_pico);

							if(bpm_inst >= 40.0f && bpm_inst <= 200.0f)
							{
								BPM = (BPM == 0)? bpm_inst : (0.75f * BPM + 0.25f * bpm_inst);
							}
							muestras_desde_pico = 0;
						}
						ac_ir_prev2 = ac_ir_prev1;
						ac_ir_prev1 = ac_ir;

						// --- Ventana de 50 muestras para SpO2 ---
						sum_sq_red += ac_red * ac_red;
						sum_sq_ir += ac_ir * ac_ir;
						win_count++;

						if(win_count >= WINDOW_SIZE)
						{
							float32_t ac_rms_red = sqrtf(sum_sq_red/(float32_t)WINDOW_SIZE);
							float32_t ac_rms_ir = sqrtf(sum_sq_ir/(float32_t)WINDOW_SIZE);

							if(ac_rms_ir > 10.0f && dc_red > 0.0f && dc_ir > 0.0f)
							{
								float32_t R = (ac_rms_red * dc_ir) / (dc_red * ac_rms_ir);
								float32_t SpO2_inst = (-45.060f * R * R) + (30.354f * R) + 94.845f;

								if(SpO2_inst > 100.0f)
									SpO2_inst = 100.0f;
								if(SpO2_inst < 70.0f)
									SpO2_inst = 70.0f;

								SpO2 = SpO2_inst;
							}
							sum_sq_red = 0.0f;
							sum_sq_ir = 0.0f;
							win_count = 0;
						}
					}
				}
			}
		}
		valores.bpm = (uint8_t) BPM;
		valores.spo2 = (uint8_t) SpO2;
		valores.dedo_detectado = dedo_detectado;

		xQueueOverwrite(Valores_MAX30102,&valores);
		vTaskDelay(pdMS_TO_TICKS(40));
	}
}

void vTaskEMG(void *pvParameters)
{
	while(1)
	{

	}
}

void vTaskDisplay(void *pvParameters)
{
	uint32_t values_ADC[MUESTRAS_EMG];
	Datos_MAX values_max30102;
	BaseType_t queue_ADC = pdFALSE, queue_MAX30102 = pdFALSE;

	while(1)
	{
		// Recivo los datos por cola y ploteo la señal temporales y su FFT
		queue_ADC = xQueueReceive(Valores_ADC,values_ADC,0);
		// Recivo los datos BPM y SpO2 por cola y los muestro por pantalla
		queue_MAX30102 = xQueueReceive(Valores_MAX30102, &values_max30102, 00);
		vTaskDelay(pdMS_TO_TICKS(30));

		if(queue_ADC == pdPASS)
			Ploteo_Senal_Temp(values_ADC,ILI9341_YELLOW);
		if(queue_MAX30102 == pdPASS)
			Actualizar_MAX30102(values_max30102.bpm, values_max30102.spo2, values_max30102.dedo_detectado);
	}
}

void Ploteo_Senal_Temp(uint32_t *vector_señal, ili9341_color_t color_trazo)
{
	// 1. Se borra la pantalla para limpiar la onda anterior
	ili9341_fill_rect(lcd, ILI9341_BLACK, TIME_EJE_X_MIN, TIME_EJE_Y_MIN, 220, TIME_MARCO_ALTURA);

	// 2. Se crea una variable para guardar el punto anterior al que se plotea
	uint16_t x0 = TIME_X_SCALE(0);
	uint16_t y0 = TIME_Y_SCALE(vector_señal[0]);

	// 3. Se recorre el vector
	for(uint32_t i = 1 ; i < CANTIDAD_PUNTOS ; i++)
	{
		uint16_t x = TIME_X_SCALE(i); 				// Se escala al ancho del marco temporal
		uint16_t y = TIME_Y_SCALE(vector_señal[i]);	// Se escala al alto del marco temporal

		// Trazo de la linea
		ili9341_draw_line(lcd, color_trazo, x0, y0, x, y);

		x0 = x;
		y0 = y;
	}
	Ploteo_FFT(vector_señal,color_trazo);
}

void Ploteo_FFT(uint32_t *vector_señal, ili9341_color_t color_trazo)
{
	float32_t fft_in[CANTIDAD_PUNTOS];
	float32_t fft_out[CANTIDAD_PUNTOS];
	float32_t fft_mag[CANTIDAD_PUNTOS/2];

	uint32_t num_bins = CANTIDAD_PUNTOS/2;

	// 1. Se borra la pantalla para limpiar la onda anterior
	ili9341_fill_rect(lcd, ILI9341_BLACK, FFT_EJE_X_MIN, FFT_EJE_Y_MIN, 220, FFT_MARCO_ALTURA);

	// 2. Pasar a float y restar offset DC (2047.5f) para no aplastar los armónicos
	for(uint32_t i = 0; i < CANTIDAD_PUNTOS ; i++)
		fft_in[i] = (float32_t)(vector_señal[i]) - (float32_t)(DAC_12B/2);

	// 3. Ejecutar FFT real y calcular magnitud de cada bin complejo
	arm_rfft_fast_f32(&fft_handler, fft_in, fft_out, 0);
	arm_cmplx_mag_f32(fft_out, fft_mag, CANTIDAD_PUNTOS/2);
	fft_mag[0] = 0.0f;

	// 4. Buscar el pico máximo para normalizar la altura al recuadro
	float32_t max_mag = 0.0f;
	uint32_t max_idx = 0;
	arm_max_f32(fft_mag, num_bins, &max_mag, &max_idx);

	if(max_mag < 1.0f)
		max_mag = 1.0f;

	// 5. Dibujar fundamental única en el centro y armónicos (k >= 2) a izquierda y derecha
	uint16_t paso_x = (FFT_EJE_X_MAX - FFT_EJE_X_CENTRO) / FFT_BINS_LADO;

	// A) Dibujar la fundamental (bin k = 1) una sola vez en el centro del recuadro
	uint16_t fund_h = (uint16_t)((fft_mag[1] * (FFT_EJE_Y_MAX - FFT_EJE_Y_MIN)) / max_mag);
	if (fund_h > 0)
	{
		uint16_t y_fund = FFT_EJE_Y_MAX - fund_h;
		ili9341_fill_rect(lcd, color_trazo, FFT_EJE_X_CENTRO - 1, y_fund, 3, fund_h);
	}

	// B) Dibujar los armónicos (k >= 2) espejados a izquierda y derecha de la fundamental
	for (uint32_t k = 2; k <= FFT_BINS_LADO; k++)
	{
		uint16_t bar_h = (uint16_t)((fft_mag[k] * (FFT_EJE_Y_MAX - FFT_EJE_Y_MIN)) / max_mag);

		if (bar_h > 0)
		{
			uint16_t offset_x = (k - 1) * paso_x;
			uint16_t x_der    = FFT_EJE_X_CENTRO + offset_x;
			uint16_t x_izq    = FFT_EJE_X_CENTRO - offset_x;
			uint16_t y        = FFT_EJE_Y_MAX - bar_h;

			ili9341_fill_rect(lcd, color_trazo, x_der, y, 2, bar_h);
			ili9341_fill_rect(lcd, color_trazo, x_izq, y, 2, bar_h);
		}
	}
}

void Actualizar_MAX30102(uint8_t BPM ,uint8_t SpO2 ,uint8_t state)
{
	char str_buf[8];

	snprintf(str_buf, sizeof(str_buf), "%3i", BPM);
	ili9341_text_attr_t txt_val = {.font = &ili9341_font_16x26, .fg_color = ILI9341_WHITE, .bg_color = ILI9341_BLACK, .origin_x = 232, .origin_y = 66};
	ili9341_draw_string(lcd, txt_val, str_buf);

	snprintf(str_buf, sizeof(str_buf), "%3i", SpO2);
	txt_val.origin_x = 232;
	txt_val.origin_y = 163;
	ili9341_draw_string(lcd, txt_val, str_buf);

	// Marco Estado
	ili9341_text_attr_t txt_lbl = {.font = &ili9341_font_7x10, .fg_color = ILI9341_LIGHTGREY, .bg_color = ILI9341_BLACK, .origin_x = 238, .origin_y = 223};

	if(state == 1)
		ili9341_draw_string(lcd, txt_lbl, "CON DEDO   ");
	else
		ili9341_draw_string(lcd, txt_lbl, "SIN DEDO   ");
}

void UI_Dibujar_Marco(void)
{
	// Se pone el fondo de la pantalla de color negro
	ili9341_fill_screen(lcd, ILI9341_BLACK);

	// Bordes exteriores y lineas divisoras del grafico
	ili9341_draw_rect(lcd, ILI9341_LIGHTGREY, 0, 0, 320, 240);									// Cuadrado exterior
	ili9341_draw_line(lcd, ILI9341_LIGHTGREY, 0, MARCO_CABECERA_Y, 319, MARCO_CABECERA_Y);		// Linea en X para delimitar la cabecera
	ili9341_draw_line(lcd, ILI9341_LIGHTGREY, MARCO_X, MARCO_CABECERA_Y, MARCO_X, 239);			// Linea en Y para delimitar la cabecera
	ili9341_draw_line(lcd, ILI9341_LIGHTGREY, 0, MARCO_SENALES_Y, MARCO_X, MARCO_SENALES_Y);	// Linea en X para separar las señales temp y FFT
	ili9341_draw_line(lcd, ILI9341_LIGHTGREY, MARCO_X, MARCO_HR_Y, 319, MARCO_HR_Y);			// Linea en Y para separar los datos de Heart Rate de las señales
	ili9341_draw_line(lcd, ILI9341_LIGHTGREY, MARCO_X, MARCO_Ox_Y, 319, MARCO_Ox_Y);			// Linea en Y para separar los datos del oximetro de las señales

	// Header
	ili9341_text_attr_t txt_hdr = {.font = &ili9341_font_7x10, .fg_color = ILI9341_WHITE, .bg_color = ILI9341_BLACK, .origin_x = 8, .origin_y = 10};
	ili9341_draw_string(lcd, txt_hdr, "MONITOR BIOMEDICO - TD2");

	txt_hdr.fg_color = ILI9341_YELLOW;
	txt_hdr.origin_x = 195;
	ili9341_draw_string(lcd, txt_hdr, "GRUPO 5: ALTERINO");

	// Etiquetas para los graficos
	ili9341_text_attr_t txt_sub = {.font = &ili9341_font_7x10, .fg_color = ILI9341_DARKGREY, .bg_color = ILI9341_BLACK, .origin_x = 150, .origin_y = 30};
	ili9341_draw_string(lcd, txt_sub, "TIEMPO (s)");

	txt_sub.origin_y = 136;
	ili9341_draw_string(lcd, txt_sub, "FFT (Hz)");

	// Marco Heart Rate
	ili9341_text_attr_t txt_lbl = {.font = &ili9341_font_7x10, .fg_color = ILI9341_GREEN, .bg_color = ILI9341_BLACK, .origin_x = 234, .origin_y = 36};
	ili9341_draw_string(lcd, txt_lbl, "HEART RATE");

	ili9341_text_attr_t txt_val = {.font = &ili9341_font_16x26, .fg_color = ILI9341_WHITE, .bg_color = ILI9341_BLACK, .origin_x = 232, .origin_y = 66};
	ili9341_draw_string(lcd, txt_val, " 75");

	txt_lbl.fg_color = ILI9341_LIGHTGREY;
	txt_lbl.origin_x = 288;
	txt_lbl.origin_y = 80;
	ili9341_draw_string(lcd, txt_lbl, "BPM");

	// Marco Oximetro
	txt_lbl.fg_color = ILI9341_CYAN;
	txt_lbl.origin_x = 238;
	txt_lbl.origin_y = 133;
	ili9341_draw_string(lcd, txt_lbl, "SATURACION");

	txt_val.origin_x = 232;
	txt_val.origin_y = 163;
	ili9341_draw_string(lcd, txt_val, " 98");

	txt_lbl.fg_color = ILI9341_LIGHTGREY;
	txt_lbl.origin_x = 282;
	txt_lbl.origin_y = 177;
	ili9341_draw_string(lcd, txt_lbl, "%SpO2");

	// Marco Estado
	txt_lbl.fg_color = ILI9341_LIGHTGREY;
	txt_lbl.origin_x = 238;
	txt_lbl.origin_y = 223;
	ili9341_draw_string(lcd, txt_lbl, "ESTADO: OK");

}
