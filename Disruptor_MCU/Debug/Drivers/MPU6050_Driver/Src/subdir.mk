################################################################################
# Automatically-generated file. Do not edit!
# Toolchain: GNU Tools for STM32 (13.3.rel1)
################################################################################

# Add inputs and outputs from these tool invocations to the build variables 
C_SRCS += \
../Drivers/MPU6050_Driver/Src/ArduinoWrapper.c \
../Drivers/MPU6050_Driver/Src/I2Cdev.c \
../Drivers/MPU6050_Driver/Src/MPU6050.c \
../Drivers/MPU6050_Driver/Src/helper_3dmath.c 

OBJS += \
./Drivers/MPU6050_Driver/Src/ArduinoWrapper.o \
./Drivers/MPU6050_Driver/Src/I2Cdev.o \
./Drivers/MPU6050_Driver/Src/MPU6050.o \
./Drivers/MPU6050_Driver/Src/helper_3dmath.o 

C_DEPS += \
./Drivers/MPU6050_Driver/Src/ArduinoWrapper.d \
./Drivers/MPU6050_Driver/Src/I2Cdev.d \
./Drivers/MPU6050_Driver/Src/MPU6050.d \
./Drivers/MPU6050_Driver/Src/helper_3dmath.d 


# Each subdirectory must supply rules for building sources it contributes
Drivers/MPU6050_Driver/Src/%.o Drivers/MPU6050_Driver/Src/%.su Drivers/MPU6050_Driver/Src/%.cyclo: ../Drivers/MPU6050_Driver/Src/%.c Drivers/MPU6050_Driver/Src/subdir.mk
	arm-none-eabi-gcc "$<" -mcpu=cortex-m7 -std=gnu11 -g3 -DDEBUG -DUSE_PWR_LDO_SUPPLY -DUSE_HAL_DRIVER -DSTM32H743xx -c -I../Core/Inc -I../Drivers/DRV8825_Driver/Inc -I../Drivers/MPU6050_Driver/Inc -I../Drivers/STM32H7xx_HAL_Driver/Inc -I../Drivers/STM32H7xx_HAL_Driver/Inc/Legacy -I../Drivers/CMSIS/Device/ST/STM32H7xx/Include -I../Drivers/CMSIS/Include -I../USB_DEVICE/App -I../USB_DEVICE/Target -I../Middlewares/ST/STM32_USB_Device_Library/Core/Inc -I../Middlewares/ST/STM32_USB_Device_Library/Class/CDC/Inc -O0 -ffunction-sections -fdata-sections -Wall -fstack-usage -fcyclomatic-complexity -MMD -MP -MF"$(@:%.o=%.d)" -MT"$@" --specs=nano.specs -mfpu=fpv5-d16 -mfloat-abi=hard -mthumb -o "$@"

clean: clean-Drivers-2f-MPU6050_Driver-2f-Src

clean-Drivers-2f-MPU6050_Driver-2f-Src:
	-$(RM) ./Drivers/MPU6050_Driver/Src/ArduinoWrapper.cyclo ./Drivers/MPU6050_Driver/Src/ArduinoWrapper.d ./Drivers/MPU6050_Driver/Src/ArduinoWrapper.o ./Drivers/MPU6050_Driver/Src/ArduinoWrapper.su ./Drivers/MPU6050_Driver/Src/I2Cdev.cyclo ./Drivers/MPU6050_Driver/Src/I2Cdev.d ./Drivers/MPU6050_Driver/Src/I2Cdev.o ./Drivers/MPU6050_Driver/Src/I2Cdev.su ./Drivers/MPU6050_Driver/Src/MPU6050.cyclo ./Drivers/MPU6050_Driver/Src/MPU6050.d ./Drivers/MPU6050_Driver/Src/MPU6050.o ./Drivers/MPU6050_Driver/Src/MPU6050.su ./Drivers/MPU6050_Driver/Src/helper_3dmath.cyclo ./Drivers/MPU6050_Driver/Src/helper_3dmath.d ./Drivers/MPU6050_Driver/Src/helper_3dmath.o ./Drivers/MPU6050_Driver/Src/helper_3dmath.su

.PHONY: clean-Drivers-2f-MPU6050_Driver-2f-Src

