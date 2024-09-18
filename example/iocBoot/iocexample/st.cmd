#!../../bin/linux-x86_64/example

#- You may have to change example to something else
#- everywhere it appears in this file

< envPaths

cd "${TOP}"

## Register all support components
dbLoadDatabase "dbd/example.dbd"
example_registerRecordDeviceDriver pdbbase

#####################################################
# ADtED 

ADtEDCreateFactory(0)

epicsEnvSet PORT "T1"
< $(ADTED)/st.cmd.config

#asynSetTraceIOMask("$(PORT)",0,0xFF)
#asynSetTraceMask("$(PORT)",0,0xFF)

#####################################################

## Load record instances
#dbLoadRecords("db/example.db","user=mkp")

cd "${TOP}/iocBoot/${IOC}"
iocInit

## Start any sequence programs
#seq sncxxx,"user=mkp"
