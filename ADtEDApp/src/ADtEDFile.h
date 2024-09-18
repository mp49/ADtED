/**
 * \brief File handling routines for ADtED
 *
 * Very similar to ADnED software.
 *
 * More detailed documentation can be found in the source file.
 *
 * \author Matt Pearson 
 * \date Sept, 2024
 *
 */


#ifndef ADTEDFILE_H
#define ADTEDFILE_H

#include "epicsTypes.h"

#define ADTEDFILE_MAX_STRING 256

class ADtEDFile {

 public:
  ADtEDFile(const char *fileName);
  virtual ~ADtEDFile();
  
  void closeFile(void);
  epicsUInt32 getSize(void);
  void readDataIntoIntArray(epicsUInt32 **pArray);
  void readDataIntoDoubleArray(epicsFloat64 **pArray);
  
 private:

  //Private dynamic
  epicsUInt32 m_Size;
  FILE *p_FILE;
  char m_fileName[ADTEDFILE_MAX_STRING];

  //Private static const
  static const epicsUInt32 s_ADTEDFILE_MAX_STRING;
  static const epicsUInt32 s_ADTEDFILE_MAX_LINES;
  static const epicsUInt32 s_ADTEDFILE_STRTOL_BASE;
  static const std::string s_className;

};

#endif //ADTEDFILE_H
