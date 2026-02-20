#include "stm32f4xx.h"
#include <stdint.h>
#include <stdio.h>

/* MPU6050 Registers */
#define MPU6050_ADDR  0x68
#define PWR_MGMT_1    0x6B
#define SMPLRT_DIV    0x19
#define CONFIG        0x1A
#define GYRO_CONFIG   0x1B
#define ACCEL_CONFIG  0x1C
#define ACCEL_XOUT_H  0x3B

void delay(void)
{
    for(int i=0;i<50000;i++);
}

/* ================= UART2 INIT ================= */
void UART2_Init(void)
{
    RCC->AHB1ENR |= RCC_AHB1ENR_GPIOAEN;
    RCC->APB1ENR |= RCC_APB1ENR_USART2EN;

    /* PA2 TX, PA3 RX */
    GPIOA->MODER &= ~(GPIO_MODER_MODE2 | GPIO_MODER_MODE3);
    GPIOA->MODER |= (2 << 4) | (2 << 6);

    GPIOA->AFR[0] |= (7 << 8) | (7 << 12);

    USART2->BRR = 0x008B;   // 115200 @16MHz
    USART2->CR1 |= USART_CR1_TE | USART_CR1_RE;
    USART2->CR1 |= USART_CR1_UE;
}

/* ================= UART PRINT ================= */
void UART2_WriteChar(char c)
{
    while(!(USART2->SR & USART_SR_TXE));
    USART2->DR = c;
}

void UART2_WriteString(char *str)
{
    while(*str)
    {
        UART2_WriteChar(*str++);
    }
}

/* printf redirection */
int __io_putchar(int ch)
{
    UART2_WriteChar(ch);
    return ch;
}

/* ================= I2C INIT ================= */
void I2C1_Init(void)
{
    RCC->AHB1ENR |= RCC_AHB1ENR_GPIOBEN;
    RCC->APB1ENR |= RCC_APB1ENR_I2C1EN;

    GPIOB->MODER &= ~(GPIO_MODER_MODE6 | GPIO_MODER_MODE7);
    GPIOB->MODER |= (2 << 12) | (2 << 14);

    GPIOB->OTYPER |= (1 << 6) | (1 << 7);
    GPIOB->PUPDR |= (1 << 12) | (1 << 14);
    GPIOB->AFR[0] |= (4 << 24) | (4 << 28);

    I2C1->CR2 = 16;
    I2C1->CCR = 80;
    I2C1->TRISE = 17;
    I2C1->CR1 |= I2C_CR1_PE;
}

/* ================= I2C WRITE ================= */
void I2C_Write(uint8_t dev, uint8_t reg, uint8_t data)
{
    while(I2C1->SR2 & I2C_SR2_BUSY);

    I2C1->CR1 |= I2C_CR1_START;
    while(!(I2C1->SR1 & I2C_SR1_SB));

    I2C1->DR = dev << 1;
    while(!(I2C1->SR1 & I2C_SR1_ADDR));
    (void)I2C1->SR2;

    while(!(I2C1->SR1 & I2C_SR1_TXE));
    I2C1->DR = reg;

    while(!(I2C1->SR1 & I2C_SR1_TXE));
    I2C1->DR = data;

    while(!(I2C1->SR1 & I2C_SR1_BTF));
    I2C1->CR1 |= I2C_CR1_STOP;
}

/* ================= I2C READ ================= */
void I2C_Read(uint8_t dev, uint8_t reg, uint8_t *buf, uint8_t len)
{
    while(I2C1->SR2 & I2C_SR2_BUSY);

    I2C1->CR1 |= I2C_CR1_START;
    while(!(I2C1->SR1 & I2C_SR1_SB));

    I2C1->DR = dev << 1;
    while(!(I2C1->SR1 & I2C_SR1_ADDR));
    (void)I2C1->SR2;

    while(!(I2C1->SR1 & I2C_SR1_TXE));
    I2C1->DR = reg;
    while(!(I2C1->SR1 & I2C_SR1_BTF));

    I2C1->CR1 |= I2C_CR1_START;
    while(!(I2C1->SR1 & I2C_SR1_SB));

    I2C1->DR = (dev << 1) | 1;
    while(!(I2C1->SR1 & I2C_SR1_ADDR));
    (void)I2C1->SR2;

    for(int i=0;i<len;i++)
    {
        if(i == len-1)
            I2C1->CR1 &= ~I2C_CR1_ACK;
        else
            I2C1->CR1 |= I2C_CR1_ACK;

        while(!(I2C1->SR1 & I2C_SR1_RXNE));
        buf[i] = I2C1->DR;
    }

    I2C1->CR1 |= I2C_CR1_STOP;
}

/* ================= MPU INIT ================= */
void MPU6050_Init(void)
{
    delay();
    I2C_Write(MPU6050_ADDR, PWR_MGMT_1, 0x00);
    I2C_Write(MPU6050_ADDR, SMPLRT_DIV, 0x07);
    I2C_Write(MPU6050_ADDR, CONFIG, 0x00);
    I2C_Write(MPU6050_ADDR, GYRO_CONFIG, 0x00);
    I2C_Write(MPU6050_ADDR, ACCEL_CONFIG, 0x00);
}

/* ================= MAIN ================= */
int main(void)
{
    int16_t Accel[3], Gyro[3], Temp;
    uint8_t buffer[14];

    UART2_Init();
    I2C1_Init();
    MPU6050_Init();

    printf("MPU6050 Ready\r\n");

    while(1)
    {
        I2C_Read(MPU6050_ADDR, ACCEL_XOUT_H, buffer, 14);

        Accel[0] = (buffer[0]<<8) | buffer[1];
        Accel[1] = (buffer[2]<<8) | buffer[3];
        Accel[2] = (buffer[4]<<8) | buffer[5];
        Temp     = (buffer[6]<<8) | buffer[7];
        Gyro[0]  = (buffer[8]<<8) | buffer[9];
        Gyro[1]  = (buffer[10]<<8) | buffer[11];
        Gyro[2]  = (buffer[12]<<8) | buffer[13];

        printf("AX:%d AY:%d AZ:%d | GX:%d GY:%d GZ:%d\r\n",
                Accel[0], Accel[1], Accel[2],
                Gyro[0], Gyro[1], Gyro[2]);

        delay();
    }
}
