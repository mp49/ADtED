#!/home/controls/common/python_env/main/env_calc/bin/python

import sys
from epics import caget, caput

def main():

    adted_start = "ST99:Det:T1:Start"
    adted_stop = "ST99:Det:T1:Stop"
    adted_status = "ST99:Det:T1:DetectorState_RBV"

    status = 0
    for i in range(100):
        
        caput(adted_start, 1, wait=True)
        status = caget(adted_status, use_monitor=False)
        if (status != 1):
            print("Start Error ", status)
            sys.exit(1)
            
        caput(adted_stop, 1, wait=True)
        status = caget(adted_status, use_monitor=False)
        if (status != 0):
            print("Stop Error ", status)
            sys.exit(1)

if __name__ == "__main__":
    main()

    
