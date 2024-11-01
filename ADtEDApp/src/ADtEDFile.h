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

#include <vector>
#include <string>
#include <fstream>

#include "epicsTypes.h"

#define ADTEDFILE_MAX_STRING 256

class ADtEDFile {

 public:
  ADtEDFile(const std::string &fileName);
  virtual ~ADtEDFile();

  // Delete the copy constructor (to match std::ifstream)
  ADtEDFile& operator=(const std::string &fileName) = delete;
  ADtEDFile(const ADtEDFile&) = delete;
  
  void closeFile(void);
  epicsUInt32 getSize(void);
  template <typename T> void readDataIntoArray(std::vector<T> &vec);
  
 private:

  //Private dynamic
  epicsUInt32 m_size;
  std::ifstream m_file;
  std::string m_fileName;

  //Private static const
  static const epicsUInt32 s_ADTEDFILE_MAX_STRING;
  static const epicsUInt32 s_ADTEDFILE_MAX_LINES;
  static const epicsUInt32 s_ADTEDFILE_STRTOL_BASE;
  static const std::string s_className;

};

#endif //ADTEDFILE_H
