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

#ifndef __SERIALIZE_H__
#define __SERIALIZE_H__

#include <stdint.h>
#include <unistd.h>
#include <stdio.h>
#include <string.h>

inline int Serialize_WriteSync(int Stream, uint32_t Sync)               { return write(Stream, &Sync, sizeof(uint32_t)); }
inline int Serialize_WriteName(int Stream, const char *Name)            { return write(Stream, Name, strlen(Name)+1); }
// inline int Serialize_WriteData(int Stream, const void *Data, int Bytes) { return write(Stream, Data, Bytes); }
// inline int Serialize_ReadData (int Stream, void *Data, int Bytes)       { return read (Stream, Data, Bytes); }
int Serialize_WriteData(int Stream, const void *Data, int Bytes);
int Serialize_ReadData (int Stream, void *Data, int Bytes);

inline int Serialize_WriteSync(FILE *Stream, uint32_t Sync)               { return fwrite(&Sync, 1, sizeof(uint32_t), Stream); }
inline int Serialize_WriteName(FILE *Stream, const char *Name)            { return fwrite(Name,  1, strlen(Name)+1,   Stream); }
inline int Serialize_WriteData(FILE *Stream, const void *Data, int Bytes) { return fwrite(Data,  1, Bytes,            Stream); }
inline int Serialize_ReadData (FILE *Stream, void *Data, int Bytes)       { return fread (Data,  1, Bytes,            Stream); }

int Serialize_FindSync(int Stream, uint32_t Sync);
int Serialize_ReadName(int Stream, char *Name, int MaxBytes);

int Serialize_FindSync(FILE *Stream, uint32_t Sync);
int Serialize_ReadName(FILE *Stream, char *Name, int MaxBytes);

#endif // __SERIALIZE_H__
