#ifndef APRSMSG_H
#define APRSMSG_H

class APRS_PipeMsg
{ public:
   static const int MaxLen = 180;
   static const int MaxQueue = 16;
   char Text[MaxLen+1];

   APRS_PipeMsg()
   { Text[0]=0; }
};

#endif
