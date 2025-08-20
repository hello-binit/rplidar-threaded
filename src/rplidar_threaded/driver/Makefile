# Target name
TARGET      = librplidar.so

# Directories
DIR_OBJS    = .objects
DIR_SDK     = ./rplidar_sdk/output/Linux/Release

# Compiler & flags
CC          = gcc
CX          = g++
CCFLAGS     = -O2 -DLINUX -D_GNU_SOURCE -Wall $(INCLUDES) -g -fPIC
CXFLAGS     = -O2 -DLINUX -D_GNU_SOURCE -Wall $(INCLUDES) -g -shared -fPIC
LNKCC       = $(CX)
LNKFLAGS    = -shared

# Include paths
INCLUDES   += -I./rplidar_sdk/sdk/include -I./rplidar_sdk/sdk/src

# Libraries
LIBRARIES  += -lpthread $(DIR_SDK)/libsl_lidar_sdk.a

# Source files
SOURCES = rplidar.cpp

# Object files
OBJECTS  = $(addsuffix .o,$(addprefix $(DIR_OBJS)/,$(basename $(notdir $(SOURCES)))))

# Default rule
all: $(TARGET)

# Build target
$(TARGET): make_directory $(OBJECTS)
	$(LNKCC) $(LNKFLAGS) $(OBJECTS) -o $(TARGET) $(LIBRARIES)

# Object directory
make_directory:
	mkdir -p $(DIR_OBJS)

# Compile .cpp to .o
$(DIR_OBJS)/%.o: ./%.cpp
	$(CX) $(CCFLAGS) -c $< -o $@

# Clean rule
clean:
	rm -rf $(TARGET) $(DIR_OBJS) core *~ *.a *.so *.lo *.out __pycache__
