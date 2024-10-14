/**
 * Class to open and read a mapping file for ADtED.
 * The mapping files are for the pixel event 
 * mapping.
 * 
 * The file format is expected to be a ASCII
 * text, with the first line specifying the number
 * of lines in the file. Each line will have a CR
 * and no spaces. Each line corresponds to a pixel 
 * number (with the 2nd line in the file representing
 * the first pixel ID in a detector pixel number range).
 *
 * The class provides functions to open, close and read 
 * the file (converting to either ints or floats). The 
 * array that is populated is expected to be managed by the 
 * calling code.
 * 
 * Much of this was copied from the old ADnED. 
 * Various updates were applied.
 * 
 * TODO: this class could be improved by the use of templated 
 *       functions and the streams and stringstream libraries.
 *
 * \author Matt Pearson
 * \date Sept 2024
 */

#include "stdio.h"
#include "stdlib.h"
#include "string.h"
#include "errno.h"
#include <stdexcept>
#include "unistd.h"

#include "ADtEDFile.h"

using std::runtime_error;
using std::string;

const epicsUInt32 ADtEDFile::s_ADTEDFILE_MAX_STRING = ADTEDFILE_MAX_STRING;
const epicsUInt32 ADtEDFile::s_ADTEDFILE_MAX_LINES = 1000000;
const epicsUInt32 ADtEDFile::s_ADTEDFILE_STRTOL_BASE = 10;
const string ADtEDFile::s_className = "ADtEDFile";

/**
 * Constructor. This will open the file and try to read
 * the length from the first line. If any error is encountered
 * then a std::runtime_error exception is thrown.
 */
ADtEDFile::ADtEDFile(const char *fileName) 
{
  string functionName(s_className + "::" + __func__);

  m_Size = 0;
  p_FILE = NULL;
  strncpy(m_fileName, fileName, s_ADTEDFILE_MAX_STRING-1);

  if (strlen(fileName) != 0) {

    printf("%s. Opening File: %s\n", functionName.c_str(), m_fileName);
    
    if ((p_FILE = fopen(m_fileName, "r")) == NULL) {
      perror(functionName.c_str());
      throw runtime_error("File could not be opened.");
    }
    
    char line[s_ADTEDFILE_MAX_STRING] = {0};
    char *end = NULL;
    
    //Get size of array (1st line in file)
    fgets(line, s_ADTEDFILE_MAX_STRING-1, p_FILE);
    long int size = strtol(line, &end, s_ADTEDFILE_STRTOL_BASE);
    m_Size = static_cast<epicsUInt32>(size);
    if ((errno != ERANGE) && (end != line)) {
      printf("%s. expected number of lines: %d.\n", functionName.c_str(), m_Size);
    } else {
      fprintf(stderr, "%s. ERROR: failed to get array size. line: %s\n", functionName.c_str(), line);
      throw runtime_error("Failed to read size");
    }
    
  }
  
}

/**
 * Destructor. This will close the file handle.
 */
ADtEDFile::~ADtEDFile()
{
  string functionName(s_className + "::" + __func__);
  
  if (p_FILE != NULL) {
    if (fclose(p_FILE)) {
      perror(functionName.c_str());
    } else {
      p_FILE = NULL;
    }
  }
  
}

/**
 * Return the size of the file read from the first line.
 * @return size
 */
epicsUInt32 ADtEDFile::getSize()
{
  return m_Size;
}

/**
 * Read the rest of file line by line. Convert each
 * number to an int, and populate array. It is expected that
 * the array has already been allocated with at least
 * a number of elements (returned by the ADtEDFile::getSize()
 * function).
 * @param Pointer to array of epicsUInt32.
 */
void ADtEDFile::readDataIntoIntArray(epicsUInt32 **pArray)
{
  const char *whitespace = "# \n\t";
  char line[s_ADTEDFILE_MAX_STRING] = {0};
  char *end = NULL;
  epicsUInt32 index = 0;

  string functionName(s_className + "::" + __func__);
  
  if (p_FILE == NULL) {
    throw runtime_error("p_FILE is NULL.");
  }

  if (*pArray == NULL) {
    throw runtime_error("Array pointer is NULL.");
  }

  while (fgets(line, s_ADTEDFILE_MAX_STRING-1, p_FILE)) {
    if (index >= m_Size) {
      fprintf(stderr, "%s. More lines than expected. Stopping.\n", functionName.c_str());
      break;
    }
    //Remove newline
    line[strlen(line)-1]='\0';
    //reject any whitespace
    if (strpbrk(line, whitespace) == NULL) {
      long int new_index = strtol(line, &end, s_ADTEDFILE_STRTOL_BASE);
      //Populate array
      if ((errno != ERANGE) && (end != line)) {
        (*pArray)[index] = static_cast<epicsUInt32>(new_index);
        ++index;
      } else {
        fprintf(stderr, "%s: Stopping due to bad reading in line: %s.\n", functionName.c_str(), line);
        throw runtime_error("Could not convert line to int.");
      }
    } else {
      fprintf(stderr, "%s: Stopping due to whitespace in line: %s.\n", functionName.c_str(), line);
      throw runtime_error("Whitespace in file not allowed.");
    }
    memset(line, 0, sizeof(line));
  }
  printf("%s. Read %d data lines.\n", functionName.c_str(), index);
  
}

/**
 * Read the rest of file line by line. Convert each
 * number to an double, and populate array. It is expected that
 * the array has already been allocated with at least
 * a number of elements (returned by the ADtEDFile::getSize()
 * function).
 * @param Pointer to array of epicsFloat64.
 */
void ADtEDFile::readDataIntoDoubleArray(epicsFloat64 **pArray)
{
  const char *whitespace = "# \n\t";
  char line[s_ADTEDFILE_MAX_STRING] = {0};
  char *end = NULL;
  epicsUInt32 index = 0;

  string functionName(s_className + "::" + __func__);
  
  if (p_FILE == NULL) {
    throw runtime_error("p_FILE is NULL.");
  }

  if (*pArray == NULL) {
    throw runtime_error("Array pointer is NULL.");
  }

  while (fgets(line, s_ADTEDFILE_MAX_STRING-1, p_FILE)) {
    if (index >= m_Size) {
      fprintf(stderr, "%s. More lines than expected. Stopping.\n", functionName.c_str());
      break;
    }
    //Remove newline
    line[strlen(line)-1]='\0';
    //reject any whitespace
    if (strpbrk(line, whitespace) == NULL) {
      double factor = strtod(line, &end);
      //Populate array
      if ((errno != ERANGE) && (end != line)) {
        (*pArray)[index] = static_cast<epicsFloat64>(factor);
        ++index;
      } else {
        fprintf(stderr, "%s: Stopping due to bad reading in line: %s.\n", functionName.c_str(), line);
        throw runtime_error("Could not convert line to double.");
      }
    } else {
      fprintf(stderr, "%s: Stopping due to whitespace in line: %s.\n", functionName.c_str(), line);
      throw runtime_error("Whitespace in file not allowed.");
    }
    memset(line, 0, sizeof(line));
  }
  printf("%s. Read %d data lines.\n", functionName.c_str(), index);

}

