#ifndef __USDDECK_H__
#define __USDDECK_H__

#include <stdint.h>
#include <stdbool.h>
#include <stddef.h>

enum usddeckLoggingMode_e
{
  usddeckLoggingMode_Disabled = 0,
  usddeckLoggingMode_SynchronousStabilizer,
  usddeckLoggingMode_Asynchronous,
};

// returns true if logging is enabled
bool usddeckLoggingEnabled(void);

// Start logging (same as usd.logging = 1). A new file is created whose name
// is rebuilt with the current usddeckFilenameTag(). Blocks until the file is
// open or timeoutMs elapses (also waits for the deck to finish reading
// config.txt after boot). Returns true if the file is open.
bool usddeckStartLogging(uint32_t timeoutMs);

// Stop logging (same as usd.logging = 0), flush the buffer and close the
// log file. Blocks until the file is closed or timeoutMs elapses.
// Returns true if the file is closed (or no logging was active).
bool usddeckStopLogging(uint32_t timeoutMs);

// Called once while config.txt is parsed. Writes a tag that is appended to
// the file name from config.txt (before the 2-digit counter). Weak default
// writes an empty string; override it to put e.g. sensor count / rate in it.
void usddeckFilenameTag(char* buf, size_t size);

// returns the current logging mode
enum usddeckLoggingMode_e usddeckLoggingMode(void);

// returns the desired logging frequency
int usddeckFrequency(void);

// For synchronous logging: add a new log entry
void usddeckTriggerLogging(void);

// returns size of current file if logging is stopped (0 otherwise)
uint32_t usddeckFileSize(void);

// Read "length" number of bytes at "offset" into "buffer" of current file
// Only works if logging is stopped
bool usddeckRead(uint32_t offset, uint8_t* buffer, uint16_t length);

#endif //__USDDECK_H__
