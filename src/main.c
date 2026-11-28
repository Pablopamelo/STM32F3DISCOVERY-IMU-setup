#include "stm32f303xc.h" // Plik z adresami bazowymi rejestrów (np. GPIOE = 0x48001000)
#include <stdint.h>
#include <stdlib.h>

uint8_t position = 0;
int16_t max = 0;

volatile int16_t xAngle = 0;
volatile float xRateDps = 0.0f;

volatile int16_t yAngle = 0;
volatile float yRateDps = 0.0f;

volatile int16_t zAngle = 0;
volatile float zRateDps = 0.0f;

volatile uint32_t msTicks = 0;

void SysTick_Handler(void)
{
    msTicks++;
}

static void delay_ms(uint32_t ms)
{
    uint32_t start = msTicks;
    while ((msTicks - start) < ms) {}
}

static void ledControl(const int16_t angles[])
{ 
    max = 0;
    position = 0;
    
    for (uint8_t i = 0; i < 3; i++)
    {
        if(abs(angles[i]) > abs(max))
        {
            position = i;
            max = angles[i];
        } 
    }

    if (abs(max) < 1000)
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

    // I2C1 setup

    GPIOB->MODER &= ~(0xF << 12);
    GPIOB->MODER |= (0xA << 12); // I2C1 SDA and SCL pins set to alternative functions

    GPIOB->AFR[0] &= ~(0xFF << 24);
    GPIOB->AFR[0] |= (0x44 << 24); // I2C1 SDA and SCL pins altf setup

    GPIOB->OTYPER |= (3 << 6);
    GPIOB->PUPDR &= ~((3 << 12) | (3 << 14)); // Clear bits for PB6 and PB7
    GPIOB->PUPDR |=  ((1 << 12) | (1 << 14)); // Set 01 (Pull-up) for PB6 and PB7

    I2C1->TIMINGR = (0x1 << 28) | (0x13 << 0) | (0xF << 8) | (0x2 << 16) | (0x4 << 20); // Setting the timers

    I2C1->CR1 |= (1 << 0); // PE set to 1

    while(!(SPI1->SR & (1 << 1))); // Check the TX_buffer, if not empty, wait
    *(volatile uint8_t *)&SPI1->DR = (0x20); // sending 0010 0000 to the SPI, adres takes AD[5:0] 00(00 0000), adresses go only up to 0x38 so the 2 first bites are always write/read and autoincrement
    while(!(SPI1->SR & (1 << 0))); // Check the RX_buffer, if not empty, wait
    uint8_t trash1 = *(volatile uint8_t *)&SPI1->DR; // Emptying the DR buffor to get rid of trash bites
    while(!(SPI1->SR & (1 << 1))); // Check the TX_buffer, if not empty, wait
    *(volatile uint8_t *)&SPI1->DR = (0x0F); // sending 0000 1111 to the SPI, its the data byte, it does not contain the adress
    while(!(SPI1->SR & (1 << 0))); // Check the RX_buffer, if not empty, wait
    uint8_t trash2 = *(volatile uint8_t *)&SPI1->DR; // Emptying the DR buffor to get rid of trash bites

    GPIOE->BSRR = (1 << 3); // Setting the CS to 1

    while (1)
    { 
        GPIOE->BSRR = (1 << 19); // Resteing CS pin to zero, SPI starts listening

        while(!(SPI1->SR & (1 << 1))); // Check the TX_buffer, if not empty, wait
        *(volatile uint8_t *)&SPI1->DR = (0xE8); // 1110 1000, requesting the x-axis low byte
        while(!(SPI1->SR & (1 << 0))); // Check the RX_buffer, if not empty, wait
        uint8_t trash3 = *(volatile uint8_t *)&SPI1->DR; // Emptying the DR buffer to get rid of trash bites
        while(!(SPI1->SR & (1 << 1))); // Check the TX_buffer, if not empty, wait
        *(volatile uint8_t *)&SPI1->DR = (0x00); // Sending a dummy byte to flush out the x-axis data
        while(!(SPI1->SR & (1 << 0))); // Check the RX_buffer, if not empty, wait
        uint8_t xLow = *(volatile uint8_t *)&SPI1->DR; // Getting the lower x-axis byte read

        while(!(SPI1->SR & (1 << 1))); // Check the TX_buffer, if not empty, wait
        *(volatile uint8_t *)&SPI1->DR = (0x00); // Sending a dummy byte to flush out the x-axis data
        while(!(SPI1->SR & (1 << 0))); // Check the RX_buffer, if not empty, wait
        uint8_t xHigh = *(volatile uint8_t *)&SPI1->DR; // Getting the higher x-axis byte read


        while(!(SPI1->SR & (1 << 1))); // Check the TX_buffer, if not empty, wait
        *(volatile uint8_t *)&SPI1->DR = (0x00); // Sending a dummy byte to flush out the y-axis data
        while(!(SPI1->SR & (1 << 0))); // Check the RX_buffer, if not empty, wait
        uint8_t yLow = *(volatile uint8_t *)&SPI1->DR; // Getting the higher x-axis byte read

        while(!(SPI1->SR & (1 << 1))); // Check the TX_buffer, if not empty, wait
        *(volatile uint8_t *)&SPI1->DR = (0x00); // Sending a dummy byte to flush out the y-axis data
        while(!(SPI1->SR & (1 << 0))); // Check the RX_buffer, if not empty, wait
        uint8_t yHigh = *(volatile uint8_t *)&SPI1->DR; // Getting the higher x-axis byte read


        while(!(SPI1->SR & (1 << 1))); // Check the TX_buffer, if not empty, wait
        *(volatile uint8_t *)&SPI1->DR = (0x00); // Sending a dummy byte to flush out the z-axis data
        while(!(SPI1->SR & (1 << 0))); // Check the RX_buffer, if not empty, wait
        uint8_t zLow = *(volatile uint8_t *)&SPI1->DR; // Getting the higher x-axis byte read

        while(!(SPI1->SR & (1 << 1))); // Check the TX_buffer, if not empty, wait
        *(volatile uint8_t *)&SPI1->DR = (0x00); // Sending a dummy byte to flush out the y-axis data
        while(!(SPI1->SR & (1 << 0))); // Check the RX_buffer, if not empty, wait
        uint8_t zHigh = *(volatile uint8_t *)&SPI1->DR; // Getting the higher z-axis byte read

        GPIOE->BSRR = (1 << 3); // Setting the CS to 1

        xAngle = (int16_t)((xHigh << 8) | xLow);
        xRateDps = (float)xAngle * 0.00875f;

        yAngle = (int16_t)((yHigh << 8) | yLow);
        yRateDps = (float)yAngle * 0.00875f;

        zAngle = (int16_t)((zHigh << 8) | zLow);
        zRateDps = (float)zAngle * 0.00875f;

        const int16_t angles[3] = {xAngle, yAngle, zAngle};

        // I2C
        
        I2C1->CR2 = (0x19 << 1) | (2 << 16) | (1 << 25) | (1 << 13);
        while(!(I2C1->ISR & (1 << 1)));
        I2C1->TXDR = (0x20 << 0) | (0x77 << 0);
        I2C1->CR2 = (0x19 << 1) | (6 << 16) | (1 << 13);
        while(!(I2C1->ISR & (1 << 1)));
        I2C1->TXDR = (0x28);

        ledControl(angles);
    }
}