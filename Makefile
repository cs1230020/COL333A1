# Makefile
CXX = g++
CXXFLAGS = -std=c++17 -O3 -Wall -Wextra
TARGET = main
CHECKER = format_checker

SRCS = main.cpp village.cpp search.cpp helicopter.cpp
OBJS = $(SRCS:.cpp=.o)

# Main target
$(TARGET): $(OBJS)
	$(CXX) $(CXXFLAGS) -o $(TARGET) $(OBJS)

# Compile source files
%.o: %.cpp
	$(CXX) $(CXXFLAGS) -c $< -o $@

# Format checker target
checker: format_checker.cpp
	$(CXX) $(CXXFLAGS) -o $(CHECKER) format_checker.cpp

# Clean target
clean:
	rm -f $(OBJS) $(TARGET) $(CHECKER)

# Phony targets
.PHONY: clean checker