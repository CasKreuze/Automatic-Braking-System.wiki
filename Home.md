 <pre><code>/*
 * Automatic Breaking System Cas Kreuze.c
 *
 * This program is written for Scoozy B.V.
 * It reads sensors and gives the an signal when there is danger.
 * The sensors are a pingsensor:
 *
 * Reading and processing data from a distance pingsensor using an Arduino Uno (Atmega328P) @ 16Mhz clock speed.
 * The sensor sends out a pulse @ +- 20 Hz, the time the pulse is high has a connection with the distance of an object --> 147us/Inch.
 * So if an object is 5 inches away, the pulse will be high for 5 * 147 = 735us.
 *
 * Also a Lidar sensor:
 *
 * The module calculates the distance and sends the data via UART.
 * It has two headers with the value of 0x59, after which a dataLow and a dataHigh bit is send.
 * After samples have been taken the speed of an object is calculated.
 *
 * After the data gathering there are made up certain thresholds of speed and distance where the user will get an signal of DANGER
 *
 * Final release: 05-01-2018
 * Author : Cas Kreuze, Scoozy B.V., Hogeschool Rotterdam
 *
 */ 


//Includes
//============================================================================================//
#include <avr/io.h>
#include <avr/interrupt.h>
#include <stdbool.h>
//============================================================================================//


//Defines
//============================================================================================//
#define F_CPU 16000000											//CPU frequency
#define Baudrate 115200											//UART Baudrate
#define UBRR_VALUE (((F_CPU / (Baudrate * 8))) - 1)				//UART Baudrate set in Arduino
#define WarningRating 3											//Change this value to set the sensitivity of the system. 1 is the highest sensitivity. 99 is the lowest.
#define DangerRating 2											//Change this value to set the sensitivity of the system. 1 is the highest sensitivity. 99 is the lowest.
//============================================================================================//


//Enums
//============================================================================================//
enum {Safe, Warning, Danger}State;								//Possible States
//============================================================================================//


//Global variables
//============================================================================================//
volatile uint8_t distanceL;												//Distance (low value) data taken from the UART buffer coming from Lidar
volatile uint8_t distanceH;												//Distance (high value) data taken from the UART buffer coming from Lidar
volatile uint16_t DistanceLidar;												//Distance combined
volatile uint8_t frameByteCount = 0;									//To count which byte in the frame is current
volatile uint16_t Speed;												//Speed variable
volatile uint8_t DangerLevel;											//Danger indicator
volatile uint8_t WarningLevel;											//Warning indicator
volatile uint16_t endPulse;														//The Pulse time of the sensor
volatile uint16_t DistancePing;													//The calculated distance in centimeters
//============================================================================================//


//Function prototypes
//============================================================================================//
void calcSpeed(uint16_t Measurement);										//Function to calculate the speed out of distance readings
void getDangerlevel(void);											//Function to asses the amount of danger that is current
void UART_Transmit(uint8_t data);											//Function to send data via uart
uint32_t ConverttoCm(uint16_t Sample);										//Function to convert the pulse time to cm
void StateCheck(void);
void PingDangerLevel(uint32_t reading);
//============================================================================================//


//Interrupts
//============================================================================================//
/* UART receive complete interrupt */
ISR(USART_RX_vect)												//Data taken from the UART buffer
{
	uint8_t sample;
	
	sample = UDR0;												//Read a sample from the receiver buffer
	
	if(frameByteCount == 3)										//If its the 4th byte of the frame
	{
		frameByteCount = 0;										//Reset the counter
		distanceH = sample;										//Read the distance data high byte
		DistanceLidar = (distanceH << 8);							//Combine the data low and data high
		DistanceLidar |= distanceL;
		
		calcSpeed(DistanceLidar);									//Send the data to laptop for debugging purposes
	}
	
	if(frameByteCount == 2)										//If its the 3rd byte in the frame read the distance data low byte
	{
		distanceL = sample;
		frameByteCount++;										//Increment the counter
	}
	
	if (sample == 0x59)											//If a sample is a header increment a counter
	{
		frameByteCount++;
	}
	else if (frameByteCount != 2 && frameByteCount != 3)		//If its not a header or distance data byte reset counter
	{
		frameByteCount = 0;
	}
}

/* Pin Change Interrupt */
ISR(PCINT1_vect)													//Interrupt vector, this executes if pin 8 on the Arduino gets a logic change
{
	if((PINC &= 0x10) == 0x10)										//If input PB0 (pin 8) goes high it signals the start of the pulse
	{
		TCNT1 = 0;													//Start the timer1 at 0
	}
	if((PINC &= 0x10) == 0x0)										//If input PB0 (pin 8) goes low it signals the end of the pulse
	{
		endPulse = TCNT1;											//Get the timer value
		DistancePing = ConverttoCm(endPulse);						//Convert Sample to centimeter
		PingDangerLevel(DistancePing);
		//UART_Transmit(endPulse);									//Debugging purposes
	}
}
//============================================================================================//


//Timers and Counters
//============================================================================================//
/* Timer0 Counter, this decreases the danger level periodically so a really slow approach will not keep incrementing the danger level */

//============================================================================================//


//Main
//============================================================================================//
int main(void)
{
	int i = 0;													//Counter for debugging purposes
	int j = 0;
	
	DDRB	|=		(1 << PB0) | (1 << PB4);					// PB0 (pin 8) and PB3(pin 12) as output

	UBRR0H	=	(UBRR_VALUE >> 8);								//Setting the Baudrate register high value
	UBRR0L	=	UBRR_VALUE;										//Setting the Baudrate register low value
	UCSR0A	|=	(1<<U2X0);										//Setting the data sample to double speed to make Baudrate error less
	UCSR0C	|=	(1<<UCSZ01) | (1<<UCSZ00);						//Initializing UART, setting frame to 8 data bits
	UCSR0B	|=	(1<<RXCIE0) | (1<<TXEN0) | (1<<RXEN0);			//Setting receiver interrupt enable, transmitter enable and receiver enable... Transmitter for debugging purposes
		
 	PCICR	|=	(1 << PCIE1);											//Set Pin change interrupt for group PCINT0 to PCINT7
 	PCMSK1	|=	(1 << PCINT12);											//Set Pin change interrupt for only PCINT0 (PB0) This is pin 8 on the Arduino Uno
	
 	TCCR1A	|=	0x00;											//Set 16bits timer in normal running mode
 	TCCR1B	|=	0x02;											//Set 16bits timer with an clock/64 prescaler (250kHz) to fit the 147us/Inch resolution
	
	sei();														//Set interrupts

	State = Safe;												//Set state to safe

	while (1)
	{
		StateCheck();
// 		if (i > 1000)
// 		{
// 			UART_Transmit(DangerLevel);								//Send to laptop for debugging purposes
// 			UART_Transmit(WarningLevel);
// 			UART_Transmit(Speed);
// 
//  		UART_Transmit(distanceH);
//  		UART_Transmit(distanceL);
// 			UART_Transmit()
// 			i = 0;
// 		}
// 		i++;
		if (State == Safe)
		{
			PORTB &=~ (1 << PB0);
			PORTB &=~ (1 << PB4);
		}
		else if(State == Warning)
		{
			PORTB |= (1 << PB0);									//Set output for Warning LED
		}
		else if (State == Danger)
		{
			PORTB |= (1 << PB4);									//Set output for warning sound
			PORTB |= (1 << PB0);									//Set output for Warning LED
		}
		
		if (WarningLevel == 0 && DangerLevel == 0)
		{
			j++;
			if (j > 1000)
			{
				State = Safe;
				j = 0;
			}
		}
	}
}
//============================================================================================//

//Functions
//============================================================================================//
/* Calculate the danger level out of distance readings */
void calcSpeed(uint16_t Measurement)
{
	static uint8_t samplenumber = 0;									//Sample tracker
	static uint16_t value0 = 0;											//First sample
	static uint16_t value1 = 0;											//Second sample
	bool closer;														//Variable if object is closing in or moving away

	switch(samplenumber)											//To store the measurements alternately
	{
		case 0:
		value0 = Measurement;									//Store first measurement
		samplenumber = 1;										//So next measurement goes to a different variable
		break;
		case 1:
		value1 = Measurement;									//Store 2nd measurement
		samplenumber = 0;										//So next measurement goes to a different variable
		break;
		default:
		break;
	}
	
	if (samplenumber == 0 && (value1) < value0)							//When value0 is first and value1 is second and the object is closing in
	{
		Speed = value0 - value1;
		closer = true;
	}
	else if (samplenumber == 1 && (value0) < value1)					//When value1 is first and value0 is second and the object is closing in
	{
		Speed = value1 - value0;
		closer = true;
	}
	else if (samplenumber == 0 && ((value0) < value1))					//When value0 is first and value1 is second and the object going away
	{
		Speed = value1 - value0;
		closer = false;
	}
	else if (samplenumber == 1 && (value1) < value0)					//When value0 is first and value1 is second and the object is closing in
	{
		Speed = value0 - value1;
		closer = false;
	}
	else
	{																		//Else speed = 0
		Speed = 0;
		closer = false;
	}
	
	if (closer == true)
	{
		getDangerlevel();
	}
	else
	{
		if (DangerLevel > 0)
		{
			DangerLevel--;
		}
		if (WarningLevel > 0)
		{
			WarningLevel--;
		}
	}
	
}

/* Function to convert the pulse time to cm */
uint32_t ConverttoCm(uint16_t Sample)
{
	uint32_t value;
	
	if(Sample > 9400)									//Error return, any sample longer than 9400 ticks of timer1 is above the max pulse length of the sensor
	{
		return -1;
	}
	else
	{
		value = Sample * 260000 / 0xFF;					//Sample multiplied by the max of the time of the timer (260000us) and divided by the maximum of ticks of the timer (16 bit timer) this gives the total time of pulse high in us
		return (value / 58);							//Divide by 147us/inch which is 58us/cm
	}
}

/* To determine if the object is an threat or not */
void getDangerlevel(void)
{
		if (Speed > 5 && DistanceLidar < 1200)											//Speed is above 0,5m/s and closer than 1,2m
		{
			if (DistanceLidar < 1000)
			{
				DangerLevel++;
			}
			else
			{
				WarningLevel++;
			}
		}
		else if (Speed > 10 && DistanceLidar < 2400)										//Speed is above 1m/s and closer than 2,4m
		{
			if (DistanceLidar < 1500/*580*/)
			{
				DangerLevel++;
			}
			else
			{
				WarningLevel++;
			}
		}
		else if (Speed > 15 && DistanceLidar < 3800)										//Speed is above 1,5m/s and closer than 3,8m
		{
			if (DistanceLidar < 2000/*960*/)
			{
				DangerLevel++;
			}
			else
			{
				WarningLevel++;
			}
		}
		else if (Speed > 20 && DistanceLidar < 5200)										//Speed is above 2m/s and closer than 5,2m
		{
			if (DistanceLidar < 2500/*1500*/)
			{
				DangerLevel++;
			}
			else
			{
				WarningLevel++;
			}
		}
		else if (Speed > 25 && DistanceLidar < 6800)										//Speed is above 2,5m/s and closer than 6,8m
		{
			if (DistanceLidar < 3000/*2050*/)
			{
				DangerLevel++;
			}
			else
			{
				WarningLevel++;
			}
		}
		else if (Speed > 30 && DistanceLidar < 8500)										//Speed is above 3m/s and closer than 8,5m
		{
			if (DistanceLidar < 3500)
			{
				DangerLevel++;
			}
			else
			{
				WarningLevel++;
			}
		}
		else if (Speed > 35 && DistanceLidar < 10200)									//Speed is above 3,5m/s and closer than 10,2m
		{
			if (DistanceLidar < 4000)
			{
				DangerLevel++;
			}
			else
			{
				WarningLevel++;
			}
		}
		else if (Speed > 40 && DistanceLidar < 12000)									//Speed is above 4m/s and closer than 12m
		{
			if (DistanceLidar < 4500)
			{
				DangerLevel++;
			}
			else
			{
				WarningLevel++;
			}
		}
		else if (DistanceLidar < 330)
		{
			DangerLevel++;
		}
}

void PingDangerLevel(uint32_t reading)				
{
	if (reading < 150)
	{
		WarningLevel++;
	}
	
	if (reading < 50)
	{
		DangerLevel++;
	}	
}

void StateCheck(void)
{
		if (DangerLevel > DangerRating)
		{
			State = Danger;
		}
		else if (WarningLevel > WarningRating)
		{
			State = Warning;
		}
		else
		{
			State = Safe;
		}
}

/* Send data over UART when buffer is empty */
void UART_Transmit(uint8_t data)
{
	/* Wait for empty transmit buffer */
	while ( !( UCSR0A & (1<<UDRE0)) )
	;
	/* Put data into buffer, sends the data */
	UDR0 = data;
}
//============================================================================================//
</code></pre>