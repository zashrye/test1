# 跨平台编译器配置，Windows(MinGW)/macOS/Linux通用
CC ?= gcc
# 编译参数：C99标准 + 头文件路径（当前目录+unity目录） + 开启警告
CFLAGS = -Wall -Wextra -g -std=c99 -I./ -I./unity
# 链接数学库（适配math.h中的函数）
LDFLAGS = -lm
# 所有需要编译的C文件：核心代码 + Unity框架
SRCS = pid.c test_pid.c ./unity/unity.c
# 生成的可执行文件名
TARGET = pid_test

# 默认目标：执行make时，自动编译+运行测试
all: build run

# 编译目标：将所有C文件编译为可执行文件
build:
	$(CC) $(CFLAGS) $(SRCS) -o $(TARGET) $(LDFLAGS)

# 运行目标：执行编译后的测试程序
run:
	./$(TARGET)

# 清理目标：删除编译产物（可执行文件、目标文件等）
clean:
	rm -f $(TARGET) *.o *.exe *.pdb

# 伪目标：避免与同名文件冲突
.PHONY: all build run clean