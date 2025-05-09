TOP=../..

include $(TOP)/configure/CONFIG
#----------------------------------------
#  ADD MACRO DEFINITIONS AFTER THIS LINE
#=============================

#==================================================
# build a support library

LIBRARY_IOC += ADtED

# install ADtED.dbd into <top>/dbd
DBD += ADtED.dbd

# specify all source files to be compiled and added to the library
ADtED_SRCS += tEDChannel.cpp
ADtED_SRCS += ADtEDFile.cpp
ADtED_SRCS += ADtED.cpp
ADtED_SRCS += ADtEDAxis.c
ADtED_SRCS += ADtEDPluginWE.cpp

ADtED_LIBS += $(EPICS_BASE_IOC_LIBS)

#===========================

include $(TOP)/configure/RULES
#----------------------------------------
#  ADD RULES AFTER THIS LINE

