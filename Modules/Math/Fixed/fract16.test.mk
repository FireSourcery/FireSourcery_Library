CC = gcc
LIBRARY_DIR = ../../../FireSourcery_Library
CFLAGS = -O1 -I . -I .. -I ../unity -I $(LIBRARY_DIR) -I $(LIBRARY_DIR)/Math/Fixed
SRC = $(LIBRARY_DIR)/Math/Fixed/Fract16.c $(LIBRARY_DIR)/Math/Fixed/Q.c
TEST_SRC = ../unity/unity.c test_Fract16.c
TARGET = test_Fract16

all: $(TARGET)

$(TARGET): $(SRC) $(TEST_SRC)
	$(CC) $(CFLAGS) $(SRC) $(TEST_SRC) -o $(TARGET)

run: $(TARGET)
	./$(TARGET)

clean:
	rm -f $(TARGET)