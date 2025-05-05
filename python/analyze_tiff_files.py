#!/bin/python

"""
Diagnostic script to parse generated time-series TIFF files.

Run this script in the directory containing the TIFF files.
It will sort through all the files in the current directory, then
sort them based on the file index, print out the statistics and 
provide an option to plot one of them for manual inspection.

The filename structure is assumed to be:
{filename}_{fileindex}.{extension}

{filename} can contain additional underscores.
{fileindex} is the sorting key and it must be an integer.

Matthew Pearson
April 2025
"""

import os
import sys
import math
import numpy as np
import matplotlib.pyplot as plot
from PIL import Image


def sort_by_file_index(filename):
    """
    Provide a sorting key based on the filename convention of
    {filename}_{fileindex}.{extension}
    The {fileindex} is returned as an integer.
    """
    return int((filename.split('.')[0]).split('_')[-1])

def main():

    # Read TIFF files in current working directory
    cwd = os.getcwd()
    unsorted_tiffs = []
    for entry in os.listdir(cwd):
        if (os.path.isfile(entry) and entry.endswith(".tiff")):
            unsorted_tiffs.append(entry)
    # Sort based on {fileindex} key
    tiffs = sorted(unsorted_tiffs, key=sort_by_file_index)
    if (len(tiffs) == 0):
        print("No TIFF files found in " + cwd)
        sys.exit(1)
    print("Analyzing " + str(len(tiffs)) + " TIFF files...")

    count = 0
    total_array = []
    min_array = []
    max_array = []
    mean_array = []
    # Analyze each file, print statistics and build arrays for plotting
    for tiff in tiffs:
        image_obj = Image.open(tiff)
        if (image_obj != None):
            array_data = np.array(image_obj)
            total_array.append(array_data.sum())
            min_array.append(array_data.min())
            max_array.append(array_data.max())
            mean_array.append(array_data.mean())
            print(str(count) + ": " + tiff + ": Size: " + str(np.shape(array_data)) + \
                  " Total: " + str(total_array[count]) + \
                  " Min: " + str(min_array[count]) + \
                  " Max: " + str(max_array[count]) + \
                  " Mean: %.4f" % mean_array[count])
            count = count+1


    print("Do you want to plot one of the statistics?")
    print(" 0 = Skip & Finish")
    print(" 1 = Total Counts")
    print(" 2 = Min Counts")
    print(" 3 = Max Counts")
    print(" 4 = Mean Counts")
    plot_option = input("Enter Option: ")
    try:
        plot_num = int(plot_option)
    except:
        print("Invalid Option")
        sys.exit(1)
           
    fig = plot.figure(1, figsize=(20.0,11.0))
    if (plot_num == 1):
        plot.plot(total_array)
        plot.show()
    elif (plot_num == 2):
        plot.plot(min_array)
        plot.show()
    elif (plot_num == 3):
        plot.plot(max_array)
        plot.show()
    elif (plot_num == 4):
        plot.plot(mean_array)
        plot.show()
    else:
        if (plot_num != 0):
            print("Invalid Number")  
        
    print("Finished processing " + str(count) + " files.")

if __name__ == "__main__":
    main()


    
