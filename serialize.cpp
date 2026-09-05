/*
    OGN - Open Glider Network - http://glidernet.org/
    Copyright (c) 2015 The OGN Project

    A detailed list of copyright holders can be found in the file "AUTHORS".

    This program is free software: you can redistribute it and/or modify
    it under the terms of the GNU General Public License as published by
    the Free Software Foundation, either version 3 of the License, or
    (at your option) any later version.

    This program is distributed in the hope that it will be useful,
    but WITHOUT ANY WARRANTY; without even the implied warranty of
    MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
    GNU General Public License for more details.

    You should have received a copy of the GNU General Public License
    along with this software.  If not, see <http://www.gnu.org/licenses/>.
*/

#include <unistd.h>
#include <string.h>
#include <stdint.h>

#include "serialize.h"

int Serialize_WriteData(int Stream, const void *Data, int Bytes)
{ return write(Stream, Data, Bytes); }

int Serialize_ReadData (int Stream, void *Data, int Bytes)
{ int Done=0;
  for( ; Done<Bytes; )
  { int Len=read(Stream, (uint8_t *)Data+Done, Bytes-Done);
    if(Len<0) return Len;
    Done+=Len; }
  return Done; }

int Serialize_FindSync(int Stream, uint32_t Sync)                                                // find the Sync word in the stream
{ uint32_t Buffer=0;
  if(read(Stream, &Buffer, sizeof(uint32_t))!=sizeof(uint32_t)) return -1;                       // read the very first word
  if(Buffer==Sync) return 0;                                                                     // if this is our Sync then we are there !
  int Total=0;                                                                                   // Sync not found immediately: we need to skip data and hunt for it
  for( ; ; )
  { uint8_t Byte; if(read(Stream, &Byte, 1)!=1) return -1;                                       // read one byte
    Total++;                                                                                     // count the number os bytes we had to skip
    Buffer = (Buffer>>8) | ((uint32_t)Byte<<24);                                                 // slide the received wod by one byte and add the byte we just read
    if(Buffer==Sync) break; }                                                                    // if this is our Sync then we are there !
  return Total; }                                                                                // return the number of skipped bytes

int Serialize_FindSync(FILE *Stream, uint32_t Sync)
{ uint32_t Buffer=0;
  if(fread(&Buffer, 1, sizeof(uint32_t), Stream)!=sizeof(uint32_t)) return -1;
  if(Buffer==Sync) return 0;
  // printf("_FindSync() %08X <=> %08X\n", Buffer, Sync);
  int Total=0;
  for( ; ; )
  { uint8_t Byte; if(fread(&Byte, 1, 1, Stream)!=1) return -1;
    Total++;
    Buffer = (Buffer>>8) | ((uint32_t)Byte<<24);
    if(Buffer==Sync) break; }
  return Total; }

int Serialize_ReadName(int Stream, char *Name, int MaxBytes)
{ int Len=0;
  for( ; ; )
  { if(Len>=MaxBytes) return -1;
    if(read(Stream, Name+Len, 1)!=1) return -1;
    if(Name[Len]==0) break;
    Len++; }
  return Len; }

int Serialize_ReadName(FILE *Stream, char *Name, int MaxBytes)
{ int Len=0;
  for( ; ; )
  { if(Len>=MaxBytes) return -1;
    if(fread(Name+Len, 1, 1, Stream)!=1) return -1;
    if(Name[Len]==0) break;
    Len++; }
  return Len; }

