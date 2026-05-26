################################################################################
# Automatically-generated file. Do not edit!
# Toolchain: GNU Tools for STM32 (13.3.rel1)
################################################################################

-include ../makefile.init

RM := rm -rf

# All of the sources participating in the build are defined here
-include sources.mk
-include UserLibs/system_tasks/subdir.mk
-include UserLibs/mission/subdir.mk
-include UserLibs/gps_suite/subdir.mk
-include UserLibs/comp_filters/subdir.mk
-include UserLibs/autopilot_suite/subdir.mk
-include UserLibs/SPI_suite/subdir.mk
-include UserLibs/MATOPS/subdir.mk
-include UserLibs/LIS3MDL_suite/subdir.mk
-include UserLibs/ICM_suite/subdir.mk
-include UserLibs/I2C_suite/subdir.mk
-include UserLibs/HIL/subdir.mk
-include UserLibs/EKF/subdir.mk
-include UserLibs/BMP390_suite/subdir.mk
-include USB_DEVICE/Target/subdir.mk
-include USB_DEVICE/App/subdir.mk
-include Middlewares/Third_Party/FreeRTOS/Source/portable/MemMang/subdir.mk
-include Middlewares/Third_Party/FreeRTOS/Source/portable/GCC/ARM_CM4F/subdir.mk
-include Middlewares/Third_Party/FreeRTOS/Source/CMSIS_RTOS_V2/subdir.mk
-include Middlewares/Third_Party/FreeRTOS/Source/subdir.mk
-include Middlewares/ST/STM32_USB_Device_Library/Core/Src/subdir.mk
-include Middlewares/ST/STM32_USB_Device_Library/Class/CDC/Src/subdir.mk
-include Drivers/STM32H7xx_HAL_Driver/Src/subdir.mk
-include Core/Startup/subdir.mk
-include Core/Src/subdir.mk
-include objects.mk

ifneq ($(MAKECMDGOALS),clean)
ifneq ($(strip $(S_DEPS)),)
-include $(S_DEPS)
endif
ifneq ($(strip $(S_UPPER_DEPS)),)
-include $(S_UPPER_DEPS)
endif
ifneq ($(strip $(C_DEPS)),)
-include $(C_DEPS)
endif
endif

-include ../makefile.defs

OPTIONAL_TOOL_DEPS := \
$(wildcard ../makefile.defs) \
$(wildcard ../makefile.init) \
$(wildcard ../makefile.targets) \


BUILD_ARTIFACT_NAME := autopilotstmconfigh743
BUILD_ARTIFACT_EXTENSION := elf
BUILD_ARTIFACT_PREFIX :=
BUILD_ARTIFACT := $(BUILD_ARTIFACT_PREFIX)$(BUILD_ARTIFACT_NAME)$(if $(BUILD_ARTIFACT_EXTENSION),.$(BUILD_ARTIFACT_EXTENSION),)

# Add inputs and outputs from these tool invocations to the build variables 
EXECUTABLES += \
autopilotstmconfigh743.elf \

MAP_FILES += \
autopilotstmconfigh743.map \

SIZE_OUTPUT += \
default.size.stdout \

OBJDUMP_LIST += \
autopilotstmconfigh743.list \


# All Target
all: main-build

# Main-build Target
main-build: autopilotstmconfigh743.elf secondary-outputs

# Tool invocations
autopilotstmconfigh743.elf autopilotstmconfigh743.map: $(OBJS) $(USER_OBJS) D:\Matlab\MPC-Flight-Controller\src\CubeMX\autopilotstmconfigh743\autopilotstmconfigh743\STM32H743VITX_FLASH.ld makefile objects.list $(OPTIONAL_TOOL_DEPS)
	arm-none-eabi-gcc -o "autopilotstmconfigh743.elf" @"objects.list" $(USER_OBJS) $(LIBS) -mcpu=cortex-m7 -T"D:\Matlab\MPC-Flight-Controller\src\CubeMX\autopilotstmconfigh743\autopilotstmconfigh743\STM32H743VITX_FLASH.ld" --specs=nosys.specs -Wl,-Map="autopilotstmconfigh743.map" -Wl,--gc-sections -static --specs=nano.specs -mfpu=fpv5-d16 -mfloat-abi=hard -mthumb -Wl,--start-group -lc -lm -Wl,--end-group
	@echo 'Finished building target: $@'
	@echo ' '

default.size.stdout: $(EXECUTABLES) makefile objects.list $(OPTIONAL_TOOL_DEPS)
	arm-none-eabi-size  $(EXECUTABLES)
	@echo 'Finished building: $@'
	@echo ' '

autopilotstmconfigh743.list: $(EXECUTABLES) makefile objects.list $(OPTIONAL_TOOL_DEPS)
	arm-none-eabi-objdump -h -S $(EXECUTABLES) > "autopilotstmconfigh743.list"
	@echo 'Finished building: $@'
	@echo ' '

# Other Targets
clean:
	-$(RM) autopilotstmconfigh743.elf autopilotstmconfigh743.list autopilotstmconfigh743.map default.size.stdout
	-@echo ' '

secondary-outputs: $(SIZE_OUTPUT) $(OBJDUMP_LIST)

fail-specified-linker-script-missing:
	@echo 'Error: Cannot find the specified linker script. Check the linker settings in the build configuration.'
	@exit 2

warn-no-linker-script-specified:
	@echo 'Warning: No linker script specified. Check the linker settings in the build configuration.'

.PHONY: all clean dependents main-build fail-specified-linker-script-missing warn-no-linker-script-specified

-include ../makefile.targets
