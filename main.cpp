/*******************************************************
Project : MIG-MAG welding timer
Version : 1.1
Date    : 15.01.2021
Author  : Valiakhmetov Ayrat
Company : Russia, Kazan city
Comments: optional timer for MIG-MAG welding machines

Chip type               : ATmega8
Program type            : Application
AVR Core Clock frequency: 8,000000 MHz
Memory model            : Small
External RAM size       : 0
Data Stack size         : 256
*******************************************************/

#define F_CPU 8000000UL
#include <avr/io.h>
#include <util/delay.h>
#include <avr/eeprom.h>
#include <avr/interrupt.h>
#include <avr/wdt.h>

//порты подключения индикаторов
//Сегмент a - порт PB0
//Сегмент b - порт PB1
//Сегмент c - порт PB2
//Сегмент d - порт PB3
//Сегмент e - порт PB4
//Сегмент f - порт PB5
//Сегмент g - порт PB7
//Разряд 1 - порт PС5
//Разряд 2 - порт PС4
//Разряд 3 - порт PС3
//Разряд 4 - порт PС2
//Разряд 5 - порт PС1
//Разряд 6 - порт PС0

//hgfedcba
#define LED_minus 0b00111111 //знак минус
#define LED_none  0b01111111 //пустой экран
#define LED_0     0b01000000 //знак 0
#define LED_1     0b01111001 //знак 1
#define LED_2     0b00100100 //знак 2
#define LED_3     0b00110000 //знак 3
#define LED_4     0b00011001 //знак 4
#define LED_5     0b00010010 //знак 5
#define LED_6     0b00000010 //знак 6
#define LED_7     0b01111000 //знак 7
#define LED_8     0b00000000 //знак 8
#define LED_9     0b00010000 //знак 9
#define LED_F     0b00001110

#define DIGIT_1   0b00100000 //разряд 1
#define DIGIT_2   0b00010000 //разряд 2
#define DIGIT_3   0b00001000 //разряд 3
#define DIGIT_4   0b00000100 //разряд 4
#define DIGIT_5   0b00000010 //разряд 5
#define DIGIT_6   0b00000001 //разряд 6

// маски для кнопок (PORTD)
#define BTN_PLUS_AFTER      0b00001000
#define BTN_MINUS_AFTER     0b00000100
#define BTN_PLUS_BEFORE     0b00000010
#define BTN_MINUS_BEFORE    0b00000001
#define BTN_TIMERS          0b10000000
#define BTN_START           0b00010000

// Таблица состояний
#define STATE_IDLE       0   // Бездействие
#define STATE_BLOWDOWN   1   // Продувка (нажата кнопка на сварочной горелке)
#define STATE_WELDING    2   // Сварка
#define STATE_BLOWING    3   // Обдувка (кнопка на горелке отпущена)

#define LED_DELAY       3           // Задержка свечения цифры
#define MSEC_INC        5           // Шаг изменения таймеров
#define BUTTON_DELAY    2           // Задержка опроса кнопок *10мс
#define TIMER_MAX_DELAY 300         // Максимальная задержка для таймеров продувки и обдува
#define BOUNCE_DELAY    10          // Задержка для предотвращения дребезга
#define FS_CONTROL      ((uint16_t)0b0011001100110011)  // Контрольная последовательность для определения первого запуска
#define MSB_OFFSET      ((uint16_t*)16)	// Смещение в EEPROM для значения таймера продувки
#define MSA_OFFSET      ((uint16_t*)32)	// Смещение в EEPROM для значения таймера обдува
#define SAVE_DELAY      100         // Таймер для сохранения настроек в EEPROM *10 мс (если 0 - настройки не сохраняются)

uint16_t i = 0;             // универсальный счётчик
uint16_t timer = 0;         // основной таймер
uint16_t btn_timer = 0;     // таймер опроса кнопок (десятки мс)
uint16_t save_timer = 0;    // таймер для сохранения настроек
uint16_t msec_before = 150; // пауза до подачи, миллисекунд
uint16_t msec_after = 150;  // пауза после подачи, миллисекунд
uint16_t tmp;               // промежуточный результат
uint8_t digit = 0;          // для отображения на экране
uint8_t state = 0;          // Текущее состояние системы
uint8_t timers_enabled = 1; // Флаг разрешения таймеров
uint16_t eeprom_buffer;     // Для чтения из EEPROM
uint8_t saved_flag = 1;     // Флаг сохранения настроек

const uint8_t off_sign[3] = { 0, 10, 10 }; // Надпись OFF

const uint8_t led_numbers[12] = { LED_0, LED_1, LED_2, LED_3, LED_4, LED_5, LED_6, LED_7, LED_8, LED_9, LED_F, LED_minus }; // массив чисел
const uint8_t led_digits[6] = { DIGIT_1, DIGIT_2, DIGIT_3, DIGIT_4, DIGIT_5, DIGIT_6 };                   // массив разрядов

void show_number (uint8_t number, uint8_t digit)  //Функция вывода нужного числа в нужное знакоместо
{
	PORTB = led_numbers[number];    // выводим нужное число
	PORTC = led_digits[digit-1];    // в нужное закоместо
	_delay_ms(LED_DELAY);           // ждем задержку свечения
	PORTC=0;                        // гасим все разряды
}

ISR(TIMER1_COMPA_vect)
{
	if (timer > 0) timer--;				// Убавляем таймер примерно раз в 10 мс
	if (btn_timer > 0) btn_timer--;		// Убавляем таймер опроса кнопок
	if (save_timer > 0) save_timer--;   // Убавляем таймер сохранения настроек)
	TCNT1=0;							// обнуляем счетчик тиков
}

int main(void)
{
	DDRB=(1<<DDB7) | (1<<DDB6) | (1<<DDB5) | (1<<DDB4) | (1<<DDB3) | (1<<DDB2) | (1<<DDB1) | (1<<DDB0);
	PORTB=(0<<PORTB7) | (0<<PORTB6) | (0<<PORTB5) | (0<<PORTB4) | (0<<PORTB3) | (0<<PORTB2) | (0<<PORTB1) | (0<<PORTB0);
	
	DDRC=(0<<DDC6) | (1<<DDC5) | (1<<DDC4) | (1<<DDC3) | (1<<DDC2) | (1<<DDC1) | (1<<DDC0);
	PORTC=(1<<PORTC6) | (0<<PORTC5) | (0<<PORTC4) | (0<<PORTC3) | (0<<PORTC2) | (0<<PORTC1) | (0<<PORTC0);

	DDRD=(0<<DDD7) | (1<<DDD6) | (1<<DDD5) | (0<<DDD4) | (0<<DDD3) | (0<<DDD2) | (0<<DDD1) | (0<<DDD0);
	PORTD=(1<<PORTD7) | (0<<PORTD6) | (0<<PORTD5) | (1<<PORTD4) | (1<<PORTD3) | (1<<PORTD2) | (1<<PORTD1) | (1<<PORTD0);

	TCCR1A=0x00;	//настройка таймера
	TCCR1B=0x05;
	TCNT1=0x00;		//здесь увеличиваются тики
	OCR1A=0x30d;	// 781 тик в регистр сравнения, примерно 10 мс для таймера
	
	TIMSK=0x10; //запускаем таймер

	wdt_enable(WDTO_2S);	/*Watchdog Reset after 2 Sec*/

	// EEPROM
	asm volatile("cli");	// Disable interrupts
	eeprom_buffer = eeprom_read_word(0);    // читаем слово в нулевом смещении, должна быть контрольная последовательность
	if (eeprom_buffer == FS_CONTROL) {        // Если совпадает, значит должны быть сохранённые значения
		msec_before = eeprom_read_word(MSB_OFFSET);
		msec_after = eeprom_read_word(MSA_OFFSET);
	}
	else {                                  // Иначе - записываем контольную последовательность и значения по умолчанию
		eeprom_write_word(0, FS_CONTROL);
		eeprom_write_word(MSB_OFFSET, msec_before);
		eeprom_write_word(MSA_OFFSET, msec_after);
	}
	asm volatile("sei");	// Enable interrupts

	while (1) {
		// опрос кнопок
		if (btn_timer == 0) {   // опрашиваем кнопки по таймеру
			// Предотвращаем дребезг
			if ((!(PIND&BTN_PLUS_BEFORE)) ||
			(!(PIND&BTN_MINUS_BEFORE)) ||
			(!(PIND&BTN_PLUS_AFTER)) ||
			(!(PIND&BTN_MINUS_AFTER)) ||
			(!(PIND&BTN_TIMERS)) ||
			(!(PIND&BTN_START))
			)
			for (i = 0; i<BOUNCE_DELAY; i++);    // Пустой цикл при нажатии любой кнопки, после проверяем кнопки ещё раз
			
			if (state == STATE_IDLE) {   // Опрашиваем эти кнопки только в режиме бездействия
				// кнока + до начала сварки
				if (!(PIND&BTN_PLUS_BEFORE))  {
					// действия при нажатии
					if (msec_before < TIMER_MAX_DELAY) msec_before += MSEC_INC;
					else msec_before = TIMER_MAX_DELAY;
					save_timer = SAVE_DELAY;    // запускаем таймер сохранения
					saved_flag = 0;             // Сбрасываем флаг сохранения настроек
				}
				else  {
					// действия при ненажатой кнопке
				}
				// кнопка - до начала сварки
				if (!(PIND&BTN_MINUS_BEFORE)) {
					// действия при нажатии
					if (msec_before > 0) msec_before -= MSEC_INC;
					else msec_before = 0;
					save_timer = SAVE_DELAY;    // запускаем таймер сохранения
					saved_flag = 0;             // Сбрасываем флаг сохранения настроек
				}
				else  {
					// действия при ненажатой кнопке
				}
				// кнока + после начала сварки
				if (!(PIND&BTN_PLUS_AFTER))  {
					// действия при нажатии
					if (msec_after < TIMER_MAX_DELAY) msec_after += MSEC_INC;
					else msec_after = TIMER_MAX_DELAY;
					save_timer = SAVE_DELAY;    // запускаем таймер сохранения
					saved_flag = 0;             // Сбрасываем флаг сохранения настроек
				}
				else {
					// действия при ненажатой кнопке
				}
				// кнопка - после начала сварки
				if (!(PIND&BTN_MINUS_AFTER)) {
					// действия при нажатии
					if (msec_after > 0) msec_after -= MSEC_INC;
					else msec_after = 0;
					save_timer = SAVE_DELAY;    // запускаем таймер сохранения
					saved_flag = 0;             // Сбрасываем флаг сохранения настроек
				}
				else {
					// действия при ненажатой кнопке
				}
				// кнока разрешения таймеров
				if (!(PIND&BTN_TIMERS)) {
					// действия при нажатии
					timers_enabled = 0;
				}
				else {
					// действия при ненажатой кнопке
					timers_enabled = 1;
				}
			}
			
			// кнопка на сварочной горелке
			if (!(PIND&BTN_START)) {
				// действия при нажатии
				switch (state) {
					case STATE_IDLE:
					PORTD |=(1<<5);             // Включаем продувку на реле на PD5
					if (timers_enabled) {       // Если таймеры разрешены
						timer = msec_before;    // Запускаем таймер
						state = STATE_BLOWDOWN; // Переключаем состояние на продувку
					}
					else state = STATE_WELDING; // Если таймер запрещен - сразу переключаемся на сварку
					break;
					case STATE_BLOWDOWN:
					// ждём таймер продувки, после включаем сварку
					if (timer == 0) state = STATE_WELDING;
					break;
					case STATE_WELDING:
					PORTD |=(1<<5);
					PORTD |=(1<<6);
					break;
					case STATE_BLOWING:
					// При нажатии до завершения обдува начинаем сварку снова, но без таймера продувки
					timer = 0;              // Сброс таймера обдува
					state = STATE_WELDING;  // Запускаем сварку
					break;
				}
			}
			else  {
				// действия при ненажатой кнопке сварочной горелки
				PORTD &=~(1<<6);    // Отключаем режим сварки
				switch (state) {
					case STATE_BLOWDOWN:
					// сварка не начата, нужно отменить таймер и выключить продувку, после перейти в IDLE
					PORTD &=~(1<<6);
					timer = 0;
					state = STATE_IDLE;
					break;
					case STATE_WELDING:
					if (timers_enabled) {       // Если таймеры разрешены
						PORTD |=(1<<5);            // Запускаем обдув
						timer = msec_after;     // Запускаем таймер обдува
						state = STATE_BLOWING;  // Переключаем состояние на обдув
					}
					else {                      // Если таймеры запрещены
						PORTD &=~(1<<5);        // Выключаем обдув
						state = STATE_IDLE;
					}
					break;
					case STATE_BLOWING:
					// Ждём таймер, по завершению - выключаем обдув
					if (timer == 0) {
						PORTD &=~(1<<5);
						state = STATE_IDLE;
					}
					break;
				}
			}
			btn_timer = BUTTON_DELAY;   // Запуск таймера опроса кнопок
		}
		
		// Сохранение настроек в EEPROM
		if (state == STATE_IDLE) {  // Только в режиме ожидания
			if ((!saved_flag) && (save_timer == 0)) {   // Если настройки не сохранены И таймер отсчитал
				asm volatile("cli");	// disable interrupts
				eeprom_write_word(MSB_OFFSET, msec_before);
				eeprom_write_word(MSA_OFFSET, msec_after);
				asm volatile("sei");	// enable interrupts
				saved_flag = 1;
			}
		}
		
		// Вывод цифр на дисплей
		if (state == STATE_BLOWDOWN) tmp = timer;
		else tmp = msec_before;
		if (!timers_enabled) tmp = 0;
		for(i = 3; i >= 1; i--)
		{
			if (timers_enabled) {
				if (state == STATE_WELDING) // Первый таймер отработал и включился режим сварки
				digit = 11;                 // Тогда отображаем на нём прочерки
				else digit = tmp%10;
				show_number(digit, i);
				tmp /= 10;
			}
			else show_number(off_sign[i-1], i);
		}
		if (state == STATE_BLOWING) tmp = timer;
		else tmp = msec_after;
		if (!timers_enabled) tmp = 0;
		for(i = 6; i >= 4; i--)
		{
			if (timers_enabled) {
				digit = tmp%10;
				show_number(digit, i);
				tmp /= 10;
			}
			else show_number(off_sign[i-4], i);
		}
		wdt_reset();
	}
}

