CC = gcc
CFLAGS = -Wall -g -Iinclude -Ifreertos_kernel/include -Ifreertos_kernel/portable/ThirdParty/GCC/Posix -Ifreertos_kernel/portable/ThirdParty/GCC/Posix/utils
LDFLAGS = -pthread -lrt -lm

KERNEL_DIR = freertos_kernel
PORT_DIR = $(KERNEL_DIR)/portable/ThirdParty/GCC/Posix
MEMMANG_DIR = $(KERNEL_DIR)/portable/MemMang

SRCS = src/main.c \
       $(KERNEL_DIR)/tasks.c \
       $(KERNEL_DIR)/list.c \
       $(KERNEL_DIR)/queue.c \
       $(KERNEL_DIR)/timers.c \
       $(KERNEL_DIR)/event_groups.c \
       $(PORT_DIR)/port.c \
       $(PORT_DIR)/utils/wait_for_event.c \
       $(MEMMANG_DIR)/heap_3.c

OBJS = $(SRCS:.c=.o)
TARGET = build/flight_controller

all: $(TARGET)

$(TARGET): $(OBJS)
	@mkdir -p build
	$(CC) $(OBJS) -o $(TARGET) $(LDFLAGS)
	@echo "\nBuild complete! Run with: ./build/flight_controller"

%.o: %.c
	$(CC) $(CFLAGS) -c $< -o $@

clean:
	rm -f $(OBJS) $(TARGET)
	rm -rf build

.PHONY: all clean
