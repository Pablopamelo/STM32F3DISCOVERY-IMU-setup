#include "stm32f303xc.h"
#include <stdint.h>
#include <stdlib.h>
#include <math.h>

#define RAD_TO_DEG (180.0f / 3.14159265f)

volatile uint32_t msTicks = 0;
const uint8_t accelSensivity = 2;

uint8_t position = 0;
float max = 0;

float xRateDps = 0.0f;
float yRateDps = 0.0f;
float zRateDps = 0.0f;

uint8_t accel[6];
float roll_deg = 0.0f;
float pitch_deg = 0.0f;

uint8_t magnetm[6];
float yaw_deg = 0.0f;


void SysTick_Handler(void)
{
    msTicks++;
}

static void delay_ms(uint32_t ms)
{
    uint32_t start = msTicks;
    while ((msTicks - start) < ms) {}
}

static void ledControl(const float rateDpss[])
{ 
    max = 0;
    position = 0;
    
    for (uint8_t i = 0; i < 3; i++)
    {
        if(fabs(rateDpss[i]) > fabs(max))
        {
            position = i;
            max = rateDpss[i];
        } 
    }

    if (fabs(max) < 20)
    {
        return;
    }

    switch (position)
    {
    case 0:
        if(max < 0)
        {
            GPIOE->BSRR = (1 << 9);
        }
        else
        {
            GPIOE->BSRR = (1 << 13);
        }
        break;
    case 1:
        if(max < 0)
        {
            GPIOE->BSRR = (1 << 15);
        }
        else
        {
            GPIOE->BSRR = (1 << 11);
        }
        break;
    case 2:
        if(max < 0)
        {
            GPIOE->BSRR = (1 << 10) | (1 << 14);
        }
        else
        {
            GPIOE->BSRR = (1 << 8) | (1 << 12);
        }
        break;
    default:
        break;
    }
    delay_ms(100);
    GPIOE->BSRR = (0xFF << (8 + 16));
}

int main(void)
{

    SystemCoreClockUpdate();
    SysTick_Config(SystemCoreClock / 1000);

    // GPIOE I/O setup (enabling clock on GPIOE pin)
    RCC->AHBENR |= (1 << 17); // GPIOA Enable
    RCC->AHBENR |= (1 << 18); // GPIOB Enable
    RCC->AHBENR |= (1 << 21); // GPIOE Enable
    RCC->APB2ENR |= (1 << 12); // SPI1 Enable    
    RCC->APB1ENR |= (1 << 21); // I2C1 Enable

    // SPI1 setup (enabling SPI1_CS, SPI1_SCK, SPI1_MISO, SPI1_MOSI)
    
    // 2. Configure PE3 (CS) and LEDs PE9, PE13 as Outputs 
    // PE3 = bits 6:7, PE9 = bits 18:19, PE13 = bits 26:27
    GPIOE->MODER &= ~((3 << 6) | (0xFFFF << 16)); 
    GPIOE->MODER |=  ((1 << 6) | (0x5555 << 16)); 
    
    // Set CS (PE3) HIGH initially, turn LEDs (PE9, PE13) OFF via BSRR upper half (+16)
    GPIOE->BSRR = (1 << 3) | (0xFF << (8 + 16));

    GPIOA->MODER &= ~(0x3F << 10); // Pin PA5, PA5, PA6 3 * 2-bit masc clear => 00 0000
    GPIOA->MODER |= (0x2A << 10); // Pin PA5, PA6, PA7 3 * 2-bit set altf => 10 1010

    GPIOA->AFR[0] &= ~(0xFFF << 20); // Pin PA5, PA6, PA7 3 * 4-bit masc clear => 0000 0000 0000 
    GPIOA->AFR[0] |= (0x555 << 20); // Pin PA5(SPI1_SCK), PA6(SPI1_MISO), PA7(SPI1_MOSI) 3 * 4-bit set to altf5 => 0101 0101 0101

    SPI1->CR1 = (0x0317); // Configure CR1 with SPE = 0 (0x0357 without bit 6), SPI1_CRTL_REG1 config: 0000 0011 0101 0111 => BIDIMODE(0), BIDIOE(0), CRCEN(0), CRCNEXT(0), CRCL(0), RXONLY(0), SSM(1), SSI(1), LSBFIRST(0), SPE(1), BR[2:0](010), MSTR(1), CPOL(1), CPHA(1)
    SPI1->CR2 = (0x1700); // Configure FRXTH (Bit 12) + 8-bit Data Size (Bits 11:8 = 0111)
    SPI1->CR1 |= (1 << 6); // Enable SPI1 (SPE = 1)

    GPIOE->BSRR = (1 << 19); // Resteing CS pin to zero, SPI starts listening

    while(!(SPI1->SR & (1 << 1))); // Check the TX_buffer, if not empty, wait
    *(volatile uint8_t *)&SPI1->DR = (0x20); // sending 0010 0000 to the SPI, adres takes AD[5:0] 00(00 0000), adresses go only up to 0x38 so the 2 first bites are always write/read and autoincrement
    while(!(SPI1->SR & (1 << 0))); // Check the RX_buffer, if not empty, wait
    uint8_t trash1 = *(volatile uint8_t *)&SPI1->DR; // Emptying the DR buffor to get rid of trash bites
    while(!(SPI1->SR & (1 << 1))); // Check the TX_buffer, if not empty, wait
    *(volatile uint8_t *)&SPI1->DR = (0x0F); // sending 0000 1111 to the SPI, its the data byte, it does not contain the adress
    while(!(SPI1->SR & (1 << 0))); // Check the RX_buffer, if not empty, wait
    uint8_t trash2 = *(volatile uint8_t *)&SPI1->DR; // Emptying the DR buffor to get rid of trash bites

    GPIOE->BSRR = (1 << 3); // Setting the CS to 1

    // I2C1 Accelerometer Setup

    GPIOB->MODER &= ~(0xF << 12);
    GPIOB->MODER |= (0xA << 12); // I2C1 SDA and SCL pins set to alternative functions

    GPIOB->AFR[0] &= ~(0xFF << 24);
    GPIOB->AFR[0] |= (0x44 << 24); // I2C1 SDA and SCL pins altf setup

    GPIOB->OTYPER |= (3 << 6);
    GPIOB->PUPDR &= ~((3 << 12) | (3 << 14)); // Clear bits for PB6 and PB7
    GPIOB->PUPDR |=  ((1 << 12) | (1 << 14)); // Set 01 (Pull-up) for PB6 and PB7

    I2C1->TIMINGR = (0x1 << 28) | (0x13 << 0) | (0xF << 8) | (0x2 << 16) | (0x4 << 20); // Setting the timers

    I2C1->CR1 |= (1 << 0); // PE set to 1

    volatile uint8_t who_am_i = 0;

    // LSM303AGR: CFG_REG_A_M (0x60) = 0x8C (Temp comp ON, 100 Hz, Continuous mode)
    while (I2C1->ISR & (1 << 15));
    I2C1->CR2 = (0x1E << 1) | (2 << 16) | (1 << 25) | (1 << 13);
    while (!(I2C1->ISR & (1 << 1)));
    I2C1->TXDR = 0x60;
    while (!(I2C1->ISR & (1 << 1)));
    I2C1->TXDR = 0x8C;
    while (!(I2C1->ISR & (1 << 5)));
    I2C1->ICR = (1 << 5);

    // LSM303AGR: CFG_REG_C_M (0x62) = 0x10 (Block Data Update ON - prevents byte tearing)
    while (I2C1->ISR & (1 << 15));
    I2C1->CR2 = (0x1E << 1) | (2 << 16) | (1 << 25) | (1 << 13);
    while (!(I2C1->ISR & (1 << 1)));
    I2C1->TXDR = 0x62;
    while (!(I2C1->ISR & (1 << 1)));
    I2C1->TXDR = 0x10;
    while (!(I2C1->ISR & (1 << 5)));
    I2C1->ICR = (1 << 5);

    while (1)
    { 
        // SPI / Gyroscope Readings

        GPIOE->BSRR = (1 << 19); // Resteing CS pin to zero, SPI starts listening

        while(!(SPI1->SR & (1 << 1))); // Check the TX_buffer, if not empty, wait
        *(volatile uint8_t *)&SPI1->DR = (0xE8); // 1110 1000, requesting the x-axis low byte
        while(!(SPI1->SR & (1 << 0))); // Check the RX_buffer, if not empty, wait
        uint8_t trash3 = *(volatile uint8_t *)&SPI1->DR; // Emptying the DR buffer to get rid of trash bites
        while(!(SPI1->SR & (1 << 1))); // Check the TX_buffer, if not empty, wait
        *(volatile uint8_t *)&SPI1->DR = (0x00); // Sending a dummy byte to flush out the x-axis data
        while(!(SPI1->SR & (1 << 0))); // Check the RX_buffer, if not empty, wait
        uint8_t xGLow = *(volatile uint8_t *)&SPI1->DR; // Getting the lower x-axis byte read

        while(!(SPI1->SR & (1 << 1))); // Check the TX_buffer, if not empty, wait
        *(volatile uint8_t *)&SPI1->DR = (0x00); // Sending a dummy byte to flush out the x-axis data
        while(!(SPI1->SR & (1 << 0))); // Check the RX_buffer, if not empty, wait
        uint8_t xGHigh = *(volatile uint8_t *)&SPI1->DR; // Getting the higher x-axis byte read


        while(!(SPI1->SR & (1 << 1))); // Check the TX_buffer, if not empty, wait
        *(volatile uint8_t *)&SPI1->DR = (0x00); // Sending a dummy byte to flush out the y-axis data
        while(!(SPI1->SR & (1 << 0))); // Check the RX_buffer, if not empty, wait
        uint8_t yGLow = *(volatile uint8_t *)&SPI1->DR; // Getting the higher x-axis byte read

        while(!(SPI1->SR & (1 << 1))); // Check the TX_buffer, if not empty, wait
        *(volatile uint8_t *)&SPI1->DR = (0x00); // Sending a dummy byte to flush out the y-axis data
        while(!(SPI1->SR & (1 << 0))); // Check the RX_buffer, if not empty, wait
        uint8_t yGHigh = *(volatile uint8_t *)&SPI1->DR; // Getting the higher x-axis byte read


        while(!(SPI1->SR & (1 << 1))); // Check the TX_buffer, if not empty, wait
        *(volatile uint8_t *)&SPI1->DR = (0x00); // Sending a dummy byte to flush out the z-axis data
        while(!(SPI1->SR & (1 << 0))); // Check the RX_buffer, if not empty, wait
        uint8_t zGLow = *(volatile uint8_t *)&SPI1->DR; // Getting the higher x-axis byte read

        while(!(SPI1->SR & (1 << 1))); // Check the TX_buffer, if not empty, wait
        *(volatile uint8_t *)&SPI1->DR = (0x00); // Sending a dummy byte to flush out the y-axis data
        while(!(SPI1->SR & (1 << 0))); // Check the RX_buffer, if not empty, wait
        uint8_t zGHigh = *(volatile uint8_t *)&SPI1->DR; // Getting the higher z-axis byte read

        while(!(SPI1->SR & (1U << 1)));
        while(SPI1->SR & (1 << 7));
        GPIOE->BSRR = (1 << 3); // Setting the CS to 1

        float xGyro = (int16_t)((xGHigh << 8) | xGLow);
        xRateDps = (float)xGyro * 0.00875f;

        float yGyro = (int16_t)((yGHigh << 8) | yGLow);
        yRateDps = (float)yGyro * 0.00875f;

        float zGyro = (int16_t)((zGHigh << 8) | zGLow);
        zRateDps = (float)zGyro * 0.00875f;

        const float rateDpss[3] = {xRateDps, yRateDps, zRateDps};

        // I2C / Accelerometer Readings

        while(I2C1->ISR & (1 << 15));
        I2C1->CR2 = (0x19 << 1) | (1 << 16) | (1 << 13);
        while(!(I2C1->ISR & (1 << 1)));
        I2C1->TXDR = (0xA8);
        while(!(I2C1->ISR & (1 << 6)));
        I2C1->CR2 = (0x19 << 1) | (6 << 16) | (1 << 25) | (1 << 10) | (1 << 13);
        for(uint8_t i = 0; i < 6; i++)
        {
            while(!(I2C1->ISR & (1 << 2)));
            accel[i] = *(volatile uint8_t *)&I2C1->RXDR;
        }
        while(!(I2C1->ISR & (1 << 5)));
        I2C1->ICR = (1 << 5);
        
        float xG = (int16_t)(accel[1] << 8 | accel[0]);
        float yG = (int16_t)(accel[3] << 8 | accel[2]);
        float zG = (int16_t)(accel[5] << 8 | accel[4]);

        float roll_rad  = atan2f(yG, zG);
        float pitch_rad = atan2f(-xG, sqrtf(yG * yG + zG * zG));

        // I2C / Magnetometer Readings

        // Read 6 bytes starting at OUTX_L_REG_M (0x68) with auto-increment (| 0x80 = 0xE8)
        while (I2C1->ISR & (1 << 15));
        I2C1->CR2 = (0x1E << 1) | (1 << 16) | (1 << 13);
        while (!(I2C1->ISR & (1 << 1)));
        I2C1->TXDR = (0x68 | 0x80);
        while (!(I2C1->ISR & (1 << 6)));

        I2C1->CR2 = (0x1E << 1) | (6 << 16) | (1 << 25) | (1 << 10) | (1 << 13);
        for (uint8_t i = 0; i < 6; i++)
        {
            while (!(I2C1->ISR & (1 << 2)));
            magnetm[i] = *(volatile uint8_t *)&I2C1->RXDR;
        }
        while (!(I2C1->ISR & (1 << 5)));
        I2C1->ICR = (1 << 5);

        // LSM303AGR is little-endian and X, Y, Z order
        int16_t xM = (int16_t)((magnetm[1] << 8) | magnetm[0]);
        int16_t yM = (int16_t)((magnetm[3] << 8) | magnetm[2]);
        int16_t zM = (int16_t)((magnetm[5] << 8) | magnetm[4]);

        // Compensation

        float xMR = xM * cosf(pitch_rad) + yM * sinf(roll_rad) * sinf(pitch_rad) + zM * cosf(roll_rad) * sinf(pitch_rad);
        float yMR = yM * cosf(roll_rad) - zM * sinf(roll_rad);

        float yaw_rad = atan2f(-yMR, xMR);

        roll_deg = roll_rad * RAD_TO_DEG;
        pitch_deg = pitch_rad * RAD_TO_DEG;
        yaw_deg = yaw_rad * RAD_TO_DEG;

        const float angles[3] = {roll_deg, pitch_deg, yaw_deg};

        ledControl(rateDpss);
    }
}