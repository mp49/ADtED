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
 * the file (converting to the specified type). The array (vector) 
 * that is populated is expected to be managed by the calling code.
 * 
 * Much of this was copied from the old ADnED. Various updates 
 * were applied.
 * 
 * TODO: this class could be improved by the use of templated 
 *       functions and the streams and stringstream libraries.
 *
 * \author Matt Pearson
 * \date Sept 2024
 */

#include <iostream>
#include <sstream>
#include <vector>
#include <string>
//#include <cstdio>
#include <stdexcept>
//#include <cstring>
//#include "unistd.h"

#include "ADtEDFile.h"

using std::runtime_error;
using std::string;
using std::cout;
using std::endl;

const epicsUInt32 ADtEDFile::s_ADTEDFILE_MAX_STRING = ADTEDFILE_MAX_STRING;
const epicsUInt32 ADtEDFile::s_ADTEDFILE_MAX_LINES = 1000000;
const epicsUInt32 ADtEDFile::s_ADTEDFILE_STRTOL_BASE = 10;
const string ADtEDFile::s_className = "ADtEDFile";

/**
 * Constructor. This will open the file and try to read
 * the length from the first line. If any error is encountered
 * then a std::runtime_error exception is thrown.
 * 
 * \param fileName The file to read.
 */
ADtEDFile::ADtEDFile(const string &fileName)
{
  string functionName(s_className + "::" + __func__);

  m_size = 0;
  m_fileName = fileName;

  if (m_fileName.length() > 0) {

    cout << functionName << ". Opening file " << m_fileName << endl;
    m_file.open(m_fileName, std::ios::in);
    if (!m_file.is_open()) {
      std::perror(functionName.c_str());
      throw runtime_error("File could not be opened.");
    }

    // Read the first line, which should be the length.
    string line;
    std::getline(m_file, line);

    m_size = std::strtoul(line.c_str(), nullptr, s_ADTEDFILE_STRTOL_BASE);
    if (errno != ERANGE) {
      cout << functionName << ". Expected number of lines: " << m_size << endl;
    } else {
      fprintf(stderr, "%s. Failed to get array size. line: %s\n", functionName.c_str(), line.c_str());
      throw runtime_error("Failed to read size.");
    }
  }
  
}

/**
 * Destructor. This will close the file handle.
 */
ADtEDFile::~ADtEDFile()
{
  string functionName(s_className + "::" + __func__);
  if (m_file.is_open()) {
    // File will be closed when we go out of scope
    cout << functionName << ". Closing " << m_fileName << endl;
  }
}

/**
 * Return the size of the file read from the first line.
 *
 * \return size
 */
epicsUInt32 ADtEDFile::getSize()
{
  return m_size;
}

/**
 * Read the file line by line. Convert each number to the specfied type, 
 * and populate an array. It is expected that the array is empty and this 
 * will append elements.
 *
 * \param vec Vector of type T. Values will be appended to this.
 */
template <typename T>
void ADtEDFile::readDataIntoArray(std::vector<T> &vec)
{
  const string reject("# \n\t");
  string line;
  epicsUInt32 index = 0;

  string functionName(s_className + "::" + __func__);
  
  if (m_file.is_open() && m_size > 0) {
    
  } else {
    throw runtime_error("No valid file.");
  }
  
  while (std::getline(m_file, line)) {
    cout << "string " << line << endl;
    if (index >= m_size) {
      fprintf(stderr, "%s. More lines than expected. Stopping.\n", functionName.c_str());
      break;
    }
    // Reject any white space or comments
    size_t pos = 0;
    pos = line.find_first_of(reject);
    cout << "pos: " << pos << endl;
    cout << "npos: " << std::string::npos << endl;
    if (line.find_first_of(reject) == std::string::npos) {
      //epicsUInt32 value = std::strtoul(line, nullptr, s_ADTEDFILE_STRTOL_BASE);
      std::stringstream ss(line);
      T value;
      ss >> value;
      cout << "value " << value << endl;
      // Populate array
      if (errno != ERANGE) {
        vec.push_back(value);
        ++index;
      } else {
        fprintf(stderr, "%s. Stopping due to bad reading in line: %s.\n", functionName.c_str(), line.c_str());
        throw runtime_error("Could not convert line to int.");
      }
    } else {
      fprintf(stderr, "%s: Stopping due to whitespace in line: %s.\n", functionName.c_str(), line.c_str());
      throw runtime_error("Whitespace in file not allowed.");
    }
  }
  
  cout << functionName << ". Read " << index << " lines. Array size: " << vec.size() << endl;
}

template void ADtEDFile::readDataIntoArray(std::vector<epicsInt32> &vec);
template void ADtEDFile::readDataIntoArray(std::vector<epicsFloat64> &vec);


