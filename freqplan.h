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

#ifndef __FREQPLAN_H__
#define __FREQPLAN_H__

#include <stdint.h>

class FreqPlan
{ public:
   uint8_t       Plan;  // 1=Europe, 2=USA/Canada, 3=Australia/Chile, 4=New Zealand, 7=Japan
   // char      Name[16];
   uint8_t   Channels;  // number of channels
   uint32_t  BaseFreq;  // [Hz] base channel (#0) frequency
   uint32_t ChanSepar;  // [Hz] channel spacing
   static const uint8_t MaxChannels=65;

  public:
   void setPlan(uint8_t NewPlan=0) // preset for a given frequency plan
   { Plan=NewPlan;
          if(Plan==2) { BaseFreq=902200000; ChanSepar=400000; Channels=65; } // USA
     else if(Plan==3) { BaseFreq=917000000; ChanSepar=400000; Channels=24; } // Australia and South America
     else if(Plan==4) { BaseFreq=869225000; ChanSepar=200000; Channels= 1; } // New Zealand
     else if(Plan==5) { BaseFreq=916200000; ChanSepar=200000; Channels= 1; } // Israel
     else if(Plan==6) { BaseFreq=433200000; ChanSepar=200000; Channels= 8; } // Europe/Africa 434MHz
     else if(Plan==7) { BaseFreq=922400000; ChanSepar=200000; Channels= 1; } // Japan 922.4MHz
     else             { BaseFreq=868200000; ChanSepar=200000; Channels= 2; } // Europe/Africa 868MHz
   }

   void setPlan(int32_t Latitude, int32_t Longitude)
   { setPlan(calcPlan(Latitude, Longitude)); }

   const char *getPlanName(void) { return getPlanName(Plan); }                 // get the name of the given frequency plan
   uint32_t getCenterFreq(void) { return BaseFreq + ChanSepar/2*(Channels-1); } // get the center frequency for the given frequency plan

   static const char *getPlanName(uint8_t Plan)
   { static const char *Name[8] = { "Default", "EU/Africa", "USA/Canada", "Australia/Chile",
                                    "New Zealand", "Israel", "EU/Africa 434MHz", "Japan" } ;
     if(Plan>=8) return 0;
     return Name[Plan]; }

   uint8_t getChannel  (uint32_t Time, uint8_t Slot=0, uint8_t OGN=1) const // OGN-tracker or FLARM, UTC time, slot: 0 or 1
   { if(Channels<=1) return 0;                                              // if single channel (New Zealand) return channel #0
     if(Plan>=2)                                                            // if USA/Canada or Australia/South America
     { uint8_t Channel = FreqHopHash((Time<<1)+Slot) % Channels;            // Flarm hopping channel
       if(OGN)                                                              // OGN Tracker
       { if(Slot)                                                           // for 2nd slot
         { uint8_t Channel2 = FreqHopHash((Time<<1)) % Channels;            // use same as Flarm in the 1st slot
           if(Channel2==Channel) { Channel++; if(Channel>=Channels) Channel-=2; } // but if same then Flarm in the 2nd slot
                            else { Channel=Channel2; }
         }
         else { Channel++; if(Channel>=Channels) Channel-=2; }              // for 1st slot choose a higher channel (unless already highest, then choose a lower one)
       }
       return Channel; }                                                    // return 0..Channels-1 for USA/CA or Australia.
     return Slot^OGN; }                                                     // if Europe/South Africa: return 0 or 1 for EU freq. plan

   uint32_t getChanFrequency(int Channel) const
   { if(Channel<Channels) return BaseFreq+ChanSepar*Channel;
     return getFreqOBAND(); }

   uint32_t getFrequency(uint32_t Time, uint8_t Slot=0, uint8_t OGN=1) const
   { uint8_t Channel=getChannel(Time, Slot, OGN); return BaseFreq+ChanSepar*Channel; } // return frequency [Hz] for given UTC time and slot

   uint32_t getFreqOBAND(void) const
   { if(Plan<=1) return 869525000;                                           // Europe and default is 869.525MHz
     if(Plan==4) return 869225000;                                           // New Zealand: center of the narrow 869.20-.25 ISM band
     return 0; }

   uint32_t getFreqMESHT(void) const
   { if(Plan<=1) return 869525000;                                           // Europe and default is 869.525MHz
     return 0; }

   uint32_t getFreqFANET(void) const
   { if(Plan<=1) return 868200000;                                           // Europe and default is 868.200MHz
     if(Plan<=4) return 920800000;                                           // for USA/AU/NZ bandwidth is 500kHz
     return 0; }

   uint8_t static calcPlan(int32_t Latitude, int32_t Longitude) // get the frequency plan from Lat/Lon: 1 = Europe + Africa, 2 = USA/Canada, 3 = Australia + South America, 4 = New Zealand, 7 = Japan
   {
     // Japan and the Ryukyu island chain: use the dedicated 922.4MHz plan.
     if( (Latitude >=(20*600000)) && (Latitude <=(46*600000)) &&
         (Longitude>=(122*600000)) && (Longitude<=(154*600000)) ) return 7;

     if( (Longitude>=(-26*600000)) && (Longitude<=(60*600000)) ) return 1; // Europe + Africa: 868MHz band
     if( Latitude<(20*600000) )                                            // below 20deg latitude
     { if( ( Longitude>(164*600000)) && (Latitude<(-30*600000)) && (Latitude>(-48*600000)) ) return 4;  // => New Zealand
       return 3; }                                                         // => Australia + South America: upper half of 915MHz band
     return 2; }                                                           // => USA/Canada: full 915MHz band

  private:
   static uint32_t FreqHopHash(uint32_t Time)
   { Time  = (Time<<15) + (~Time);
     Time ^= Time>>12;
     Time += Time<<2;
     Time ^= Time>>4;
     Time *= 2057;
     return Time ^ (Time>>16); }

} ;

#endif // __FREQPLAN_H__
