################################################################################
# Automatically-generated file. Do not edit!
# Toolchain: GNU Tools for STM32 (13.3.rel1)
################################################################################

# Add inputs and outputs from these tool invocations to the build variables 
C_SRCS += \
../Middlewares/ST/STM32_USB_Device_Library/Core/Src/usbd_core.c \
../Middlewares/ST/STM32_USB_Device_Library/Core/Src/usbd_ctlreq.c \
../Middlewares/ST/STM32_USB_Device_Library/Core/Src/usbd_ioreq.c 

OBJS += \
./Middlewares/ST/STM32_USB_Device_Library/Core/Src/usbd_core.o \
./Middlewares/ST/STM32_USB_Device_Library/Core/Src/usbd_ctlreq.o \
./Middlewares/ST/STM32_USB_Device_Library/Core/Src/usbd_ioreq.o 

C_DEPS += \
./Middlewares/ST/STM32_USB_Device_Library/Core/Src/usbd_core.d \
./Middlewares/ST/STM32_USB_Device_Library/Core/Src/usbd_ctlreq.d \
./Middlewares/ST/STM32_USB_Device_Library/Core/Src/usbd_ioreq.d 


# Each subdirectory must supply rules for building sources it contributes
Middlewares/ST/STM32_USB_Device_Library/Core/Src/%.o Middlewares/ST/STM32_USB_Device_Library/Core/Src/%.su Middlewares/ST/STM32_USB_Device_Library/Core/Src/%.cyclo: ../Middlewares/ST/STM32_USB_Device_Library/Core/Src/%.c Middlewares/ST/STM32_USB_Device_Library/Core/Src/subdir.mk
	arm-none-eabi-gcc "$<" -mcpu=cortex-m7 -std=gnu11 -g -DDEBUG -DUSE_PWR_LDO_SUPPLY -DUSE_HAL_DRIVER -DSTM32H743xx -c -I"D:/Matlab/MPC-Flight-Controller/src/CubeMX/autopilotstmconfigh743/autopilotstmconfigh743/UserLibs/autopilot_suite" -I"D:/Matlab/MPC-Flight-Controller/src/CubeMX/autopilotstmconfigh743/autopilotstmconfigh743/UserLibs/EKF" -I"D:/Matlab/MPC-Flight-Controller/src/CubeMX/autopilotstmconfigh743/autopilotstmconfigh743/UserLibs/comp_filters" -I"D:/Matlab/MPC-Flight-Controller/src/CubeMX/autopilotstmconfigh743/autopilotstmconfigh743/UserLibs/global_constants" -I"D:/Matlab/MPC-Flight-Controller/src/CubeMX/autopilotstmconfigh743/autopilotstmconfigh743/UserLibs/pin_definitions" -I"D:/Matlab/MPC-Flight-Controller/src/CubeMX/autopilotstmconfigh743/autopilotstmconfigh743/UserLibs/BMP390_suite" -I"D:/Matlab/MPC-Flight-Controller/src/CubeMX/autopilotstmconfigh743/autopilotstmconfigh743/UserLibs/error_handling_suite" -I"D:/Matlab/MPC-Flight-Controller/src/CubeMX/autopilotstmconfigh743/autopilotstmconfigh743/UserLibs/gps_suite" -I"D:/Matlab/MPC-Flight-Controller/src/CubeMX/autopilotstmconfigh743/autopilotstmconfigh743/UserLibs/HIL" -I"D:/Matlab/MPC-Flight-Controller/src/CubeMX/autopilotstmconfigh743/autopilotstmconfigh743/UserLibs/I2C_suite" -I"D:/Matlab/MPC-Flight-Controller/src/CubeMX/autopilotstmconfigh743/autopilotstmconfigh743/UserLibs/ICM_suite" -I"D:/Matlab/MPC-Flight-Controller/src/CubeMX/autopilotstmconfigh743/autopilotstmconfigh743/UserLibs/LIS3MDL_suite" -I"D:/Matlab/MPC-Flight-Controller/src/CubeMX/autopilotstmconfigh743/autopilotstmconfigh743/UserLibs/MATOPS" -I"D:/Matlab/MPC-Flight-Controller/src/CubeMX/autopilotstmconfigh743/autopilotstmconfigh743/UserLibs/mission" -I"D:/Matlab/MPC-Flight-Controller/src/CubeMX/autopilotstmconfigh743/autopilotstmconfigh743/UserLibs/SPI_suite" -I"D:/Matlab/MPC-Flight-Controller/src/CubeMX/autopilotstmconfigh743/autopilotstmconfigh743/UserLibs/system_tasks" -I../Core/Inc -I../USB_DEVICE/App -I../USB_DEVICE/Target -I../Drivers/STM32H7xx_HAL_Driver/Inc -I../Drivers/STM32H7xx_HAL_Driver/Inc/Legacy -I../Middlewares/Third_Party/FreeRTOS/Source/include -I../Middlewares/Third_Party/FreeRTOS/Source/CMSIS_RTOS_V2 -I../Middlewares/Third_Party/FreeRTOS/Source/portable/GCC/ARM_CM4F -I../Middlewares/ST/STM32_USB_Device_Library/Core/Inc -I../Middlewares/ST/STM32_USB_Device_Library/Class/CDC/Inc -I../Drivers/CMSIS/Device/ST/STM32H7xx/Include -I../Drivers/CMSIS/Include -O0 -ffunction-sections -fdata-sections -Wall -O0 -ffast-math -Wall -mcpu=cortex-m7 -mfpu=fpv5-sp-d16 -mfloat-abi=hard -fstack-usage -fcyclomatic-complexity -MMD -MP -MF"$(@:%.o=%.d)" -MT"$@" --specs=nano.specs -mfpu=fpv5-d16 -mfloat-abi=hard -mthumb -o "$@"

clean: clean-Middlewares-2f-ST-2f-STM32_USB_Device_Library-2f-Core-2f-Src

clean-Middlewares-2f-ST-2f-STM32_USB_Device_Library-2f-Core-2f-Src:
	-$(RM) ./Middlewares/ST/STM32_USB_Device_Library/Core/Src/usbd_core.cyclo ./Middlewares/ST/STM32_USB_Device_Library/Core/Src/usbd_core.d ./Middlewares/ST/STM32_USB_Device_Library/Core/Src/usbd_core.o ./Middlewares/ST/STM32_USB_Device_Library/Core/Src/usbd_core.su ./Middlewares/ST/STM32_USB_Device_Library/Core/Src/usbd_ctlreq.cyclo ./Middlewares/ST/STM32_USB_Device_Library/Core/Src/usbd_ctlreq.d ./Middlewares/ST/STM32_USB_Device_Library/Core/Src/usbd_ctlreq.o ./Middlewares/ST/STM32_USB_Device_Library/Core/Src/usbd_ctlreq.su ./Middlewares/ST/STM32_USB_Device_Library/Core/Src/usbd_ioreq.cyclo ./Middlewares/ST/STM32_USB_Device_Library/Core/Src/usbd_ioreq.d ./Middlewares/ST/STM32_USB_Device_Library/Core/Src/usbd_ioreq.o ./Middlewares/ST/STM32_USB_Device_Library/Core/Src/usbd_ioreq.su

.PHONY: clean-Middlewares-2f-ST-2f-STM32_USB_Device_Library-2f-Core-2f-Src

