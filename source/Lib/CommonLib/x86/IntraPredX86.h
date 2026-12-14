/* -----------------------------------------------------------------------------
The copyright in this software is being made available under the Clear BSD
License, included below. No patent rights, trademark rights and/or 
other Intellectual Property Rights other than the copyrights concerning 
the Software are granted under this license.

The Clear BSD License

Copyright (c) 2018-2026, Fraunhofer-Gesellschaft zur Förderung der angewandten Forschung e.V. & The VVdeC Authors.
All rights reserved.

Redistribution and use in source and binary forms, with or without modification,
are permitted (subject to the limitations in the disclaimer below) provided that
the following conditions are met:

     * Redistributions of source code must retain the above copyright notice,
     this list of conditions and the following disclaimer.

     * Redistributions in binary form must reproduce the above copyright
     notice, this list of conditions and the following disclaimer in the
     documentation and/or other materials provided with the distribution.

     * Neither the name of the copyright holder nor the names of its
     contributors may be used to endorse or promote products derived from this
     software without specific prior written permission.

NO EXPRESS OR IMPLIED LICENSES TO ANY PARTY'S PATENT RIGHTS ARE GRANTED BY
THIS LICENSE. THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND
CONTRIBUTORS "AS IS" AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT
LIMITED TO, THE IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A
PARTICULAR PURPOSE ARE DISCLAIMED. IN NO EVENT SHALL THE COPYRIGHT HOLDER OR
CONTRIBUTORS BE LIABLE FOR ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL,
EXEMPLARY, OR CONSEQUENTIAL DAMAGES (INCLUDING, BUT NOT LIMITED TO,
PROCUREMENT OF SUBSTITUTE GOODS OR SERVICES; LOSS OF USE, DATA, OR PROFITS; OR
BUSINESS INTERRUPTION) HOWEVER CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER
IN CONTRACT, STRICT LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE)
ARISING IN ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE
POSSIBILITY OF SUCH DAMAGE.


------------------------------------------------------------------------------------------- */

/** \file     IntraPredX86.h
    \brief    SIMD for IntraPrediction
*/

#include "CommonLib/CommonDef.h"
#include "CommonDefX86.h"
#include "CommonLib/IntraPrediction.h"

namespace vvdec
{

#if ENABLE_SIMD_OPT_INTRAPRED
#ifdef TARGET_SIMD_X86

//#define USE_AVX2
template< X86_VEXT vext, int W >
void IntraPredAngleChroma_SIMD(int16_t* pDst,const ptrdiff_t dstStride,int16_t* pBorder,int width,int height,int deltaPos,int intraPredAngle)
{
  int deltaInt;
  int deltaFract;
  int refMainIndex;

  __m128i voffset = _mm_set1_epi16(16);
  if( W == 8 )
  {
    if( vext >= AVX2 )
    {
#ifdef USE_AVX2
      if (( width & 15 ) == 0 )
      {
       int deltaInt;
        int deltaFract;
        int refMainIndex;

        __m256i voffset = _mm256_set1_epi16(16);
        for (int k=0; k<height; k++) {

          deltaInt   = deltaPos >> 5;
          deltaFract = deltaPos & (32 - 1);

          __m256i vfract = _mm256_set1_epi16(deltaFract);
          __m256i v32minfract = _mm256_set1_epi16(32-deltaFract);
          // Do linear filtering
          for (int l=0; l<width; l+=16) {
            refMainIndex   = l+ deltaInt+1;
            __m256i vpred0 = _mm256_lddqu_si256((__m256i*)&pBorder[refMainIndex]);
            __m256i vpred1 = _mm256_lddqu_si256((__m256i*)&pBorder[refMainIndex+1]);
            vpred0 = _mm256_mullo_epi16(v32minfract, vpred0);
            vpred1 = _mm256_mullo_epi16(vfract, vpred1);
            __m256i vpred = _mm256_srli_epi16(_mm256_add_epi16(_mm256_add_epi16(vpred0, vpred1), voffset), 5);
            _mm256_storeu_si256((__m256i*)&pDst[l], vpred);
          }
          pDst+=dstStride;
          deltaPos += intraPredAngle;
        }
      }
      else // width==8
      {
        for (int k=0; k<height; k++)
        {
          deltaInt   = deltaPos >> 5;
          deltaFract = deltaPos & (32 - 1);

          __m128i vfract = _mm_set1_epi16(deltaFract);
          __m128i v32minfract = _mm_set1_epi16(32-deltaFract);
          // Do linear filtering
          for (int l=0; l<width; l+=8) {
            refMainIndex        = l+ deltaInt+1;
            __m128i vpred0 = _mm_lddqu_si128((__m128i*)&pBorder[refMainIndex]);
            __m128i vpred1 = _mm_lddqu_si128((__m128i*)&pBorder[refMainIndex+1]);
            vpred0 = _mm_mullo_epi16(v32minfract, vpred0);
            vpred1 = _mm_mullo_epi16(vfract, vpred1);
            __m128i vpred = _mm_srli_epi16(_mm_add_epi16(_mm_add_epi16(vpred0, vpred1), voffset), 5);
            _mm_storeu_si128((__m128i*)&pDst[l], vpred);
          }
          deltaPos += intraPredAngle;

          pDst+=dstStride;
        }

      }
#endif //AVX2
    }  
    else
    {
      for (int k=0; k<height; k++) {
        deltaInt   = deltaPos >> 5;
        deltaFract = deltaPos & (32 - 1);

        __m128i vfract = _mm_set1_epi16(deltaFract);
        __m128i v32minfract = _mm_set1_epi16(32-deltaFract);
        // Do linear filtering
        for (int l=0; l<width; l+=8) {
          refMainIndex        = l+ deltaInt+1;
          __m128i vpred0 = _mm_loadu_si128((__m128i*)&pBorder[refMainIndex]);
          __m128i vpred1 = _mm_loadu_si128((__m128i*)&pBorder[refMainIndex+1]);
          vpred0 = _mm_mullo_epi16(v32minfract, vpred0);
          vpred1 = _mm_mullo_epi16(vfract, vpred1);
          __m128i vpred = _mm_srli_epi16(_mm_add_epi16(_mm_add_epi16(vpred0, vpred1), voffset), 5);
          _mm_storeu_si128((__m128i*)&pDst[l], vpred);
        }
        deltaPos += intraPredAngle;

        pDst+=dstStride;
      }
    }

  }
  else if( W == 4 )
  {
    for (int k=0; k<height; k++) {
      deltaInt   = deltaPos >> 5;
      deltaFract = deltaPos & (32 - 1);

      __m128i vfract = _mm_set1_epi16(deltaFract);
      __m128i v32minfract = _mm_set1_epi16(32-deltaFract);
      // Do linear filtering
      refMainIndex        = deltaInt+1;
      __m128i vpred0 = _mm_loadu_si128((__m128i*)&pBorder[refMainIndex]);
      __m128i vpred1 = _mm_loadu_si128((__m128i*)&pBorder[refMainIndex+1]);
      vpred0 = _mm_mullo_epi16(v32minfract, vpred0);
      vpred1 = _mm_mullo_epi16(vfract, vpred1);
      __m128i vpred = _mm_srli_epi16(_mm_add_epi16(_mm_add_epi16(vpred0, vpred1), voffset), 5);
      _mm_storeu_si64( ( __m128i * )(pDst ), vpred);
      deltaPos += intraPredAngle;
      pDst+=dstStride;
    }
  }
  else
  {
    THROW_FATAL( "Unsupported size in IntraPredAngleCore_SIMD" );
  }
#if USE_AVX2

  _mm256_zeroupper();
#endif
}


template< X86_VEXT vext, int W >
void IntraPredAngleCore_SIMD(int16_t* pDstBuf,const ptrdiff_t dstStride,int16_t* refMain,int width,int height,int deltaPos,int intraPredAngle,const TFilterCoeff *ff,const bool useCubicFilter,const ClpRng& clpRng)
{
  int16_t* pDst;

  if( W == 8 )
  {
    if( vext >= AVX2 )
    {
#ifdef USE_AVX2
      __m256i shflmask1= _mm256_set_epi8(0xd, 0xc, 0xb, 0xa, 0x9, 0x8, 0x7, 0x6,   0xb, 0xa, 0x9, 0x8, 0x7, 0x6, 0x5, 0x4,
          0x9, 0x8, 0x7, 0x6, 0x5, 0x4, 0x3, 0x2,   0x7, 0x6, 0x5, 0x4, 0x3, 0x2, 0x1, 0x0 );
      __m256i offset = _mm256_set1_epi32( 32 );

      if (( width & 15 ) == 0 )
      {
        __m256i vbdmin,vbdmax;

        if (useCubicFilter)
        {
          vbdmin = _mm256_set1_epi16( clpRng.min() );
          vbdmax = _mm256_set1_epi16( clpRng.max() );
        }

        for (int y = 0; y<height; y++ )
        {
          int deltaInt   = deltaPos >> 5;
          int deltaFract = deltaPos & (32 - 1);
          int refMainIndex   = deltaInt + 1;
          pDst=&pDstBuf[y*dstStride];
          __m128i tmp = _mm_loadu_si64( ( __m128i const * )&ff[deltaFract<<2] );   //load 4 16 bit filter coeffs
          tmp = _mm_shuffle_epi32(tmp,0x44);
          __m256i coeff = _mm256_broadcastsi128_si256(tmp);
          for( int x = 0; x < width; x+=16)
          {
            __m256i src1 = _mm256_broadcastsi128_si256( _mm_loadu_si128( ( const __m128i* ) &refMain[refMainIndex     - 1] ) );
            __m256i src2 = _mm256_broadcastsi128_si256( _mm_loadu_si128( ( const __m128i* ) &refMain[refMainIndex + 4 - 1] ) );
            src1 = _mm256_shuffle_epi8(src1,shflmask1);									// -1 0 1 2  0 1 2 3 1 2 3 4  2 3 4 5
            src2 = _mm256_shuffle_epi8(src2,shflmask1);									// 3 4 5 6  4 5 6 7  5 6 7 8 6 7 8 9

            src1 = _mm256_madd_epi16 (src1, coeff);
            src2 = _mm256_madd_epi16 (src2, coeff);

            __m256i  sum  = _mm256_hadd_epi32( src1, src2 );
            sum = _mm256_permute4x64_epi64(sum,0xD8);

            sum = _mm256_add_epi32( sum, offset );
            sum = _mm256_srai_epi32( sum, 6 );

            refMainIndex+=8;
            
            src1 = _mm256_broadcastsi128_si256( _mm_loadu_si128( ( __m128i const* ) &refMain[refMainIndex     - 1] ) );
            src2 = _mm256_broadcastsi128_si256( _mm_loadu_si128( ( __m128i const* ) &refMain[refMainIndex + 4 - 1] ) );

            src1 = _mm256_shuffle_epi8(src1,shflmask1);									// -1 0 1 2  0 1 2 3 1 2 3 4  2 3 4 5
            src2 = _mm256_shuffle_epi8(src2,shflmask1);									// 3 4 5 6  4 5 6 7  5 6 7 8 6 7 8 9
            src1 = _mm256_madd_epi16 (src1, coeff);
            src2 = _mm256_madd_epi16 (src2, coeff);

            __m256i  sum1  = _mm256_hadd_epi32( src1, src2 );
            sum1 = _mm256_permute4x64_epi64(sum1,0xD8);

            sum1 = _mm256_add_epi32( sum1, offset );
            sum1 = _mm256_srai_epi32( sum1, 6 );
            __m256i
            src0 = _mm256_packs_epi32( sum, sum1 );

            src0 = _mm256_permute4x64_epi64(src0,0xD8);

            refMainIndex+=8;

            if (useCubicFilter)
              src0 = _mm256_min_epi16( vbdmax, _mm256_max_epi16( vbdmin, src0 ) );

            _mm256_storeu_si256( ( __m256i * )(pDst + x), src0);
          }
          deltaPos += intraPredAngle;
        }
      }
      else // width =8
      {
        //				printf("AVX2 Block %d \n",width);
        __m128i vbdmin,vbdmax;

        if (useCubicFilter)
        {
          vbdmin = _mm_set1_epi16( clpRng.min() );
          vbdmax = _mm_set1_epi16( clpRng.max() );
        }

        for (int y = 0; y<height; y++ )
        {
          int deltaInt   = deltaPos >> 5;
          int deltaFract = deltaPos & (32 - 1);
          int refMainIndex   = deltaInt + 1;
          pDst=&pDstBuf[y*dstStride];
          __m128i tmp = _mm_loadu_si64( ( __m128i const * )&ff[deltaFract<<2] );   //load 4 16 bit filter coeffs
          tmp = _mm_shuffle_epi32(tmp,0x44);
          __m256i coeff = _mm256_broadcastsi128_si256(tmp);
          __m256i src1 = _mm256_broadcastsi128_si256( _mm_loadu_si128( ( __m128i const* ) & refMain[refMainIndex - 1] ) );
          __m256i src2 = _mm256_broadcastsi128_si256( _mm_loadu_si128( ( __m128i const* ) & refMain[refMainIndex + 4 - 1] ) );
          src1 = _mm256_shuffle_epi8(src1,shflmask1);									// -1 0 1 2  0 1 2 3 1 2 3 4  2 3 4 5
          src2 = _mm256_shuffle_epi8(src2,shflmask1);									// 3 4 5 6  4 5 6 7  5 6 7 8 6 7 8 9

          src1 = _mm256_madd_epi16 (src1, coeff);
          src2 = _mm256_madd_epi16 (src2, coeff);

          __m256i  sum  = _mm256_hadd_epi32( src1, src2 );
          sum = _mm256_permute4x64_epi64(sum,0xD8);

          sum = _mm256_add_epi32( sum, offset );
          sum = _mm256_srai_epi32( sum, 6 );
          __m128i dest128 = _mm256_cvtepi32_epi16x( sum );

          if (useCubicFilter)
            dest128 = _mm_min_epi16( vbdmax, _mm_max_epi16( vbdmin, dest128 ) );

          _mm_storeu_si128( ( __m128i * )(pDst), dest128);
          deltaPos += intraPredAngle;
        }
      }
#endif
    }
    else
    {
      __m128i shflmask1= _mm_set_epi8( 0x9, 0x8, 0x7, 0x6, 0x5, 0x4, 0x3, 0x2,   0x7, 0x6, 0x5, 0x4, 0x3, 0x2, 0x1, 0x0 );
      __m128i shflmask2= _mm_set_epi8( 0xd, 0xc, 0xb, 0xa, 0x9, 0x8, 0x7, 0x6,   0xb, 0xa, 0x9, 0x8, 0x7, 0x6, 0x5, 0x4 );
      __m128i vbdmin,vbdmax;

      __m128i offset = _mm_set1_epi32( 32 );

      if (useCubicFilter)
      {
        vbdmin = _mm_set1_epi16( clpRng.min() );
        vbdmax = _mm_set1_epi16( clpRng.max() );
      }

      for (int y = 0; y<height; y++ )
      {
        int deltaInt   = deltaPos >> 5;
        int deltaFract = deltaPos & (32 - 1);
        int refMainIndex   = deltaInt + 1;
        pDst=&pDstBuf[y*dstStride];
        __m128i coeff = _mm_loadu_si64( ( __m128i const * )&ff[deltaFract<<2] );   //load 4 16 bit filter coeffs
        coeff = _mm_shuffle_epi32(coeff,0x44);
        for( int x = 0; x < width; x+=8)
        {
          __m128i src0 = _mm_loadu_si128( ( __m128i const * )&refMain[refMainIndex - 1] );   //load 8 16 bit reference Pels   -1 0 1 2 3 4 5 6
          __m128i src1 = _mm_shuffle_epi8(src0,shflmask1);									// -1 0 1 2  0 1 2 3
          __m128i src2 = _mm_shuffle_epi8(src0,shflmask2);									// 1 2 3 4  2 3 4 5
          src0 = _mm_madd_epi16( coeff,src1 );
          src1 = _mm_madd_epi16( coeff,src2 );
          __m128i sum  = _mm_hadd_epi32( src0, src1 );
          sum = _mm_add_epi32( sum, offset );
          sum = _mm_srai_epi32( sum, 6 );

          refMainIndex+=4;
          src0 = _mm_loadu_si128( ( __m128i const * )&refMain[refMainIndex - 1] );   //load 8 16 bit reference Pels   -1 0 1 2 3 4 5 6
          src1 = _mm_shuffle_epi8(src0,shflmask1);						                    // -1 0 1 2  0 1 2 3
          src2 = _mm_shuffle_epi8(src0,shflmask2);

          // 1 2 3 4  2 3 4 5
          src0 = _mm_madd_epi16( coeff,src1 );
          src1 = _mm_madd_epi16( coeff,src2 );

          __m128i sum1  = _mm_hadd_epi32( src0, src1 );
          sum1 = _mm_add_epi32( sum1, offset );
          sum1 = _mm_srai_epi32( sum1, 6 );
          src0 = _mm_packs_epi32( sum, sum1 );

          refMainIndex+=4;

          if (useCubicFilter)
            src0 = _mm_min_epi16( vbdmax, _mm_max_epi16( vbdmin, src0 ) );

          _mm_storeu_si128( ( __m128i * )(pDst + x), src0);

        }
        deltaPos += intraPredAngle;
      }
    }
  }
  else if( W == 4 )
  {

    __m128i shflmask1= _mm_set_epi8( 0x9, 0x8, 0x7, 0x6, 0x5, 0x4, 0x3, 0x2,   0x7, 0x6, 0x5, 0x4, 0x3, 0x2, 0x1, 0x0 );
    __m128i shflmask2= _mm_set_epi8( 0xd, 0xc, 0xb, 0xa, 0x9, 0x8, 0x7, 0x6,   0xb, 0xa, 0x9, 0x8, 0x7, 0x6, 0x5, 0x4 );
    __m128i vbdmin,vbdmax;

    __m128i offset = _mm_set1_epi32( 32 );

    if (useCubicFilter)
    {
      vbdmin = _mm_set1_epi16( clpRng.min() );
      vbdmax = _mm_set1_epi16( clpRng.max() );
    }

    for (int y = 0; y<height; y++ )
    {
      int deltaInt   = deltaPos >> 5;
      int deltaFract = deltaPos & (32 - 1);
      int refMainIndex   = deltaInt + 1;
      pDst=&pDstBuf[y*dstStride];
      __m128i coeff = _mm_loadu_si64( ( __m128i const * )&ff[deltaFract<<2] );   //load 4 16 bit filter coeffs
      coeff = _mm_shuffle_epi32(coeff,0x44);
      {
        __m128i src0 = _mm_loadu_si128( ( __m128i const * )&refMain[refMainIndex - 1] );   //load 8 16 bit reference Pels   -1 0 1 2 3 4 5 6
        __m128i src1 = _mm_shuffle_epi8(src0,shflmask1);									// -1 0 1 2  0 1 2 3
        __m128i src2 = _mm_shuffle_epi8(src0,shflmask2);									// 1 2 3 4  2 3 4 5
        src0 = _mm_madd_epi16( coeff,src1 );
        src1 = _mm_madd_epi16( coeff,src2 );
        __m128i sum  = _mm_hadd_epi32( src0, src1 );
        sum = _mm_add_epi32( sum, offset );
        sum = _mm_srai_epi32( sum, 6 );

        src0 = _mm_packs_epi32( sum, sum );

        refMainIndex+=4;

        if (useCubicFilter)
          src0 = _mm_min_epi16( vbdmax, _mm_max_epi16( vbdmin, src0 ) );

        _mm_storeu_si64( ( __m128i * )(pDst ), src0);

      }
      deltaPos += intraPredAngle;
    }
  }
  else
  {
    THROW_FATAL( "Unsupported size in IntraPredAngleCore_SIMD" );
  }
#if USE_AVX2
  _mm256_zeroupper();
#endif
}

// PDPC of one row of up to 8 samples: dst + ( ( wL * ( left - dst ) + 32 ) >> 6 ), with mulhrs and the weights wL << 9
// (mulhrs( d, wL << 9 ) = ( d * wL * 512 + 16384 ) >> 15 = ( d * wL + 32 ) >> 6). A weight 0 leaves the sample as it is.
static ALWAYS_INLINE __m128i angPdpcRow( const __m128i vDst, const __m128i vLeft, const __m128i vWeights )
{
  return _mm_add_epi16( vDst, _mm_mulhrs_epi16( _mm_sub_epi16( vLeft, vDst ), vWeights ) );
}

template<X86_VEXT vext>
void IntraPredAngPdpc_SIMD( Pel* pDst, const ptrdiff_t dstStride, const Pel* refSide, const int width, const int height, const int invAngle, const int angularScale )
{
  const int numSamples = std::min( 3 << angularScale, width );   // at most 12
  const int firstIdx   = ( 256 + invAngle ) >> 9;

  if( width < 4 )
  {
    // ISP sub-partitions of 1 or 2 samples
    IntraPredAngPdpcCore( pDst, dstStride, refSide, width, height, invAngle, angularScale );
    return;
  }

  // The side reference sample of x is at the same offset from the one of x = 0 in every row. With those offsets in a
  // 16 sample window, each row loads the window and picks the samples with two byte shuffles: vectors A for x = 0..7,
  // B for x = 8..15. Steep angles reach farther and keep the C code.
  int8_t  shuffleLo[2][16], shuffleHi[2][16];
  int16_t weights[16];
  for( int x = 0; x < 16; x++ )
  {
    const int offset = x < numSamples ? ( ( 256 + invAngle * ( x + 1 ) ) >> 9 ) - firstIdx : 0;
    if( offset > 15 )
    {
      IntraPredAngPdpcCore( pDst, dstStride, refSide, width, height, invAngle, angularScale );
      return;
    }
    // a shuffle index with the top bit set gives 0
    shuffleLo[x >> 3][2 * ( x & 7 )    ] = offset < 8 ? int8_t( 2 * offset )     : int8_t( -128 );
    shuffleLo[x >> 3][2 * ( x & 7 ) + 1] = offset < 8 ? int8_t( 2 * offset + 1 ) : int8_t( -128 );
    shuffleHi[x >> 3][2 * ( x & 7 )    ] = offset < 8 ? int8_t( -128 ) : int8_t( 2 * ( offset - 8 ) );
    shuffleHi[x >> 3][2 * ( x & 7 ) + 1] = offset < 8 ? int8_t( -128 ) : int8_t( 2 * ( offset - 8 ) + 1 );
    weights[x] = x < numSamples ? int16_t( ( 32 >> ( 2 * x >> angularScale ) ) << 9 ) : 0;
  }

  const __m128i vShuffleLoA = _mm_loadu_si128( (const __m128i*) shuffleLo[0] );
  const __m128i vShuffleHiA = _mm_loadu_si128( (const __m128i*) shuffleHi[0] );
  const __m128i vShuffleLoB = _mm_loadu_si128( (const __m128i*) shuffleLo[1] );
  const __m128i vShuffleHiB = _mm_loadu_si128( (const __m128i*) shuffleHi[1] );
  const __m128i vWeightsA   = _mm_loadu_si128( (const __m128i*) &weights[0] );
  const __m128i vWeightsB   = _mm_loadu_si128( (const __m128i*) &weights[8] );

  for( int y = 0; y < height; y++, pDst += dstStride )
  {
    const Pel*    side    = refSide + y + 1 + firstIdx;
    const __m128i vSideLo = _mm_loadu_si128( (const __m128i*) side );
    const __m128i vSideHi = _mm_loadu_si128( (const __m128i*) ( side + 8 ) );
    const __m128i vLeftA  = _mm_or_si128( _mm_shuffle_epi8( vSideLo, vShuffleLoA ), _mm_shuffle_epi8( vSideHi, vShuffleHiA ) );

    if( width >= 8 )
    {
      _mm_storeu_si128( (__m128i*) pDst, angPdpcRow( _mm_loadu_si128( (const __m128i*) pDst ), vLeftA, vWeightsA ) );
    }
    else
    {
      _mm_storel_epi64( (__m128i*) pDst, angPdpcRow( _mm_loadl_epi64( (const __m128i*) pDst ), vLeftA, vWeightsA ) );
    }

    if( numSamples > 8 )
    {
      // numSamples is 12 here, so the block is at least 16 wide
      const __m128i vLeftB = _mm_or_si128( _mm_shuffle_epi8( vSideLo, vShuffleLoB ), _mm_shuffle_epi8( vSideHi, vShuffleHiB ) );
      _mm_storeu_si128( (__m128i*) ( pDst + 8 ), angPdpcRow( _mm_loadu_si128( (const __m128i*) ( pDst + 8 ) ), vLeftB, vWeightsB ) );
    }
  }
}

template< X86_VEXT vext, int W >
void  IntraPredSampleFilter_SIMD(Pel *ptrSrc,const ptrdiff_t srcStride,PelBuf &piPred,const uint32_t uiDirMode,const ClpRng& clpRng)
{
  const int       iWidth    = piPred.width;
  const int       iHeight   = piPred.height;
  PelBuf          dstBuf    = piPred;
  Pel*            pDst      = dstBuf.buf;
  const ptrdiff_t dstStride = dstBuf.stride;

  const int scale = ((getLog2(iWidth) - 2 + getLog2(iHeight) - 2 + 2) >> 2);
  CHECK(scale < 0 || scale > 31, "PDPC: scale < 0 || scale > 2");

#if USE_AVX2
  if( W > 8 )
  {
    __m256i tmplo,tmphi;
    __m256i w64 = _mm256_set_epi16(64,64,64,64,64,64,64,64,64,64,64,64,64,64,64,64);
    __m256i w32 = _mm256_set_epi32(32,32,32,32,32,32,32,32);
    __m256i vbdmin   = _mm256_set1_epi32( clpRng.min() );
    __m256i vbdmax   = _mm256_set1_epi32( clpRng.max() );
    __m256i wl16;
    __m256i wl16start;

    if (scale==0)
    {
      wl16start = _mm256_set_epi16(0,0,0,0,0,0,0,0,0,0,0,0,0,2,8,32);
    }
    else if (scale==1)
    {
      wl16start = _mm256_set_epi16(0,0,0,0,0,0,0,0,0,0,1,2,4,8,16,32);
    }
    else if (scale==2)
    {
      wl16start = _mm256_set_epi16(0,0,0,0,1,1,2,2,4,4,8,8,16,16,32,32);
    }
    else
    {
      THROW_FATAL( "Wrong scale (" << scale << ")" );
    }


    if (uiDirMode == PLANAR_IDX || uiDirMode == DC_IDX )
    {
      for (int y = 0; y < iHeight; y++)
      {
        int wT = 32 >> std::min(31, ((y << 1) >> scale));

        __m256i wt16 = _mm256_set_epi16(wT,wT,wT,wT,wT,wT,wT,wT,wT,wT,wT,wT,wT,wT,wT,wT);
        __m256i x16left = _mm256_broadcastw_epi16(_mm_loadu_si128 ((__m128i const *) (ptrSrc+((y+1)*srcStride))));

        if (wT)
        {
          for (int x = 0; x < iWidth; x+=16)
          {
            if (x==0)
            {
              wl16=wl16start;

              __m256i x16top = _mm256_loadu_si256((__m256i *) (ptrSrc+x+1)); // load top
              __m256i x16dst = _mm256_loadu_si256((const __m256i *) (pDst+y*dstStride+x)); // load dst

              tmplo = _mm256_mullo_epi16(x16left,wl16);  //wL * left
              tmphi = _mm256_mulhi_epi16(x16left,wl16);  //wL * left
              __m256i leftlo = _mm256_unpacklo_epi16(tmplo,tmphi);
              __m256i lefthi = _mm256_unpackhi_epi16(tmplo,tmphi);

              tmplo = _mm256_mullo_epi16(x16top,wt16);    // wT*top
              tmphi = _mm256_mulhi_epi16(x16top,wt16);    // wT*top
              __m256i toplo = _mm256_unpacklo_epi16(tmplo,tmphi);
              __m256i tophi = _mm256_unpackhi_epi16(tmplo,tmphi);

              __m256i wX = _mm256_sub_epi16(w64,wl16);
              wX = _mm256_sub_epi16(wX,wt16);            // 64-wL-wT
              tmplo = _mm256_mullo_epi16(x16dst,wX);    // 64-wL-wT*dst
              tmphi = _mm256_mulhi_epi16(x16dst,wX);    // 64-wL-wT*dst
              __m256i dstlo = _mm256_unpacklo_epi16(tmplo,tmphi);
              __m256i dsthi = _mm256_unpackhi_epi16(tmplo,tmphi);

              dstlo = _mm256_add_epi32(dstlo,toplo);
              dsthi = _mm256_add_epi32(dsthi,tophi);
              dstlo = _mm256_add_epi32(dstlo,leftlo);
              dsthi = _mm256_add_epi32(dsthi,lefthi);
              dstlo = _mm256_add_epi32(dstlo,w32);
              dsthi = _mm256_add_epi32(dsthi,w32);

              dstlo =  _mm256_srai_epi32(dstlo,6);
              dsthi =  _mm256_srai_epi32(dsthi,6);

              dstlo =  _mm256_max_epi32(vbdmin,dstlo);
              dsthi =  _mm256_max_epi32(vbdmin,dsthi);
              dstlo =  _mm256_min_epi32(vbdmax,dstlo);
              dsthi =  _mm256_min_epi32(vbdmax,dsthi);

              dstlo =  _mm256_packs_epi32(dstlo,dsthi);
              dstlo =  _mm256_permute4x64_epi64 ( dstlo, ( 0 << 0 ) + ( 1 << 2 ) + ( 2 << 4 ) + ( 3 << 6 ) );

              _mm256_storeu_si256( ( __m256i * )(pDst+y*dstStride+x), dstlo );
            }
            else
            {

              __m256i x16top = _mm256_loadu_si256((__m256i *) (ptrSrc+x+1)); // load top
              __m256i x16dst = _mm256_loadu_si256((const __m256i *) (pDst+y*dstStride+x)); // load dst


              tmplo = _mm256_mullo_epi16(x16top,wt16);    // wT*top
              tmphi = _mm256_mulhi_epi16(x16top,wt16);    // wT*top
              __m256i toplo = _mm256_unpacklo_epi16(tmplo,tmphi);
              __m256i tophi = _mm256_unpackhi_epi16(tmplo,tmphi);

              __m256i wX = _mm256_sub_epi16(w64,wt16);
              tmplo = _mm256_mullo_epi16(x16dst,wX);    // 64-wL-wT*dst
              tmphi = _mm256_mulhi_epi16(x16dst,wX);    // 64-wL-wT*dst
              __m256i dstlo = _mm256_unpacklo_epi16(tmplo,tmphi);
              __m256i dsthi = _mm256_unpackhi_epi16(tmplo,tmphi);

              dstlo = _mm256_add_epi32(dstlo,toplo);
              dsthi = _mm256_add_epi32(dsthi,tophi);
              dstlo = _mm256_add_epi32(dstlo,w32);
              dsthi = _mm256_add_epi32(dsthi,w32);

              dstlo =  _mm256_srai_epi32(dstlo,6);
              dsthi =  _mm256_srai_epi32(dsthi,6);

              dstlo =  _mm256_max_epi32(vbdmin,dstlo);
              dsthi =  _mm256_max_epi32(vbdmin,dsthi);
              dstlo =  _mm256_min_epi32(vbdmax,dstlo);
              dsthi =  _mm256_min_epi32(vbdmax,dsthi);

              dstlo =  _mm256_packs_epi32(dstlo,dsthi);
              dstlo =  _mm256_permute4x64_epi64 ( dstlo, ( 0 << 0 ) + ( 1 << 2 ) + ( 2 << 4 ) + ( 3 << 6 ) );

              _mm256_storeu_si256( ( __m256i * )(pDst+y*dstStride+x), dstlo );
            }

          }  // for
        }
        else
        { // wT =0

          wl16=wl16start;
          __m256i x16dst = _mm256_loadu_si256((const __m256i *) (pDst+y*dstStride)); // load dst

          tmplo = _mm256_mullo_epi16(x16left,wl16);  //wL * left
          tmphi = _mm256_mulhi_epi16(x16left,wl16);  //wL * left
          __m256i leftlo = _mm256_unpacklo_epi16(tmplo,tmphi);
          __m256i lefthi = _mm256_unpackhi_epi16(tmplo,tmphi);

          __m256i wX = _mm256_sub_epi16(w64,wl16);
          tmplo = _mm256_mullo_epi16(x16dst,wX);    // 64-wL-wT*dst
          tmphi = _mm256_mulhi_epi16(x16dst,wX);    // 64-wL-wT*dst
          __m256i dstlo = _mm256_unpacklo_epi16(tmplo,tmphi);
          __m256i dsthi = _mm256_unpackhi_epi16(tmplo,tmphi);

          dstlo = _mm256_add_epi32(dstlo,leftlo);
          dsthi = _mm256_add_epi32(dsthi,lefthi);
          dstlo = _mm256_add_epi32(dstlo,w32);
          dsthi = _mm256_add_epi32(dsthi,w32);

          dstlo =  _mm256_srai_epi32(dstlo,6);
          dsthi =  _mm256_srai_epi32(dsthi,6);

          dstlo =  _mm256_max_epi32(vbdmin,dstlo);
          dsthi =  _mm256_max_epi32(vbdmin,dsthi);
          dstlo =  _mm256_min_epi32(vbdmax,dstlo);
          dsthi =  _mm256_min_epi32(vbdmax,dsthi);

          dstlo =  _mm256_packs_epi32(dstlo,dsthi);
          dstlo =  _mm256_permute4x64_epi64 ( dstlo, ( 0 << 0 ) + ( 1 << 2 ) + ( 2 << 4 ) + ( 3 << 6 ) );

          _mm256_storeu_si256( ( __m256i * )(pDst+y*dstStride), dstlo );
        }
      }
    }
  }
  else
#endif
  {
    __m128i tmplo8,tmphi8;
    __m128i w64_8 = _mm_set_epi16(64,64,64,64,64,64,64,64);
    __m128i w32_8 = _mm_set_epi32(32,32,32,32);
    __m128i vbdmin8   = _mm_set1_epi32( clpRng.min() );
    __m128i vbdmax8   = _mm_set1_epi32( clpRng.max() );
    __m128i wl8start,wl8start2;
    CHECK(scale < 0 || scale > 2, "PDPC: scale < 0 || scale > 2");

    if (scale==0)
    {
      wl8start = _mm_set_epi16(0,0,0,0,0,2,8,32);
      wl8start2 = _mm_set_epi16(0,0,0,0,0,0,0,0);
    }
    else if (scale==1)
    {
      wl8start = _mm_set_epi16(0,0,1,2,4,8,16,32);
      wl8start2 = _mm_set_epi16(0,0,0,0,0,0,0,0);
    }
    else if (scale==2)
    {
      wl8start = _mm_set_epi16(4,4,8,8,16,16,32,32);
      wl8start2 = _mm_set_epi16(0,0,0,0,1,1,2,2);
    }
    if (uiDirMode == PLANAR_IDX || uiDirMode == DC_IDX )
    {
      __m128i wl8 = wl8start;
      for (int y = 0; y < iHeight; y++)
      {
        int wT = 32 >> std::min(31, ((y << 1) >> scale));

        __m128i wt8 = _mm_set_epi16(wT,wT,wT,wT,wT,wT,wT,wT);
 //       __m128i x8left = _mm_broadcastw_epi16(_mm_loadu_si128 ((__m128i const *) (ptrSrc+((y+1)*srcStride))));

        __m128i x8left = _mm_loadu_si128 ((__m128i const *) (ptrSrc+((y+1)*srcStride)));
        x8left =_mm_shufflelo_epi16(x8left,0);
        x8left =_mm_shuffle_epi32(x8left,0);


        if (wT)
        {
          for (int x = 0; x < iWidth; x+=8)
          {
            __m128i x8top = _mm_loadu_si128( (__m128i*) ( ptrSrc + x + 1 ) );   // load top
            __m128i x8dst = _mm_setzero_si128();
            if( iWidth >= 8 )
              x8dst = _mm_loadu_si128( (const __m128i*) ( pDst + y * dstStride + x ) );   // load dst
            else if( iWidth == 4 )
              x8dst = _mm_loadu_si64( (const __m128i*) ( pDst + y * dstStride + x ) );    // load dst
            else if( iWidth == 2 )
              x8dst = _mm_loadu_si32( (const __m128i*) ( pDst + y * dstStride + x ) );    // load dst
            else
            {
              CHECKD( true, "wrong iWidth in IntraPredSampleFilter_SIMD, only implemented for >=8, ==4, ==2" );
            }

            if (x>8)
            {
              tmplo8 = _mm_mullo_epi16(x8top,wt8);    // wT*top
              tmphi8 = _mm_mulhi_epi16(x8top,wt8);    // wT*top
              __m128i toplo8 = _mm_unpacklo_epi16(tmplo8,tmphi8);
              __m128i tophi8 = _mm_unpackhi_epi16(tmplo8,tmphi8);


              __m128i wX = _mm_sub_epi16(w64_8,wt8);
              tmplo8 = _mm_mullo_epi16(x8dst,wX);    // 64-wL-wT*dst
              tmphi8 = _mm_mulhi_epi16(x8dst,wX);    // 64-wL-wT*dst
              __m128i dstlo8 = _mm_unpacklo_epi16(tmplo8,tmphi8);
              __m128i dsthi8 = _mm_unpackhi_epi16(tmplo8,tmphi8);

              dstlo8 = _mm_add_epi32(dstlo8,toplo8);
              dsthi8 = _mm_add_epi32(dsthi8,tophi8);
              dstlo8 = _mm_add_epi32(dstlo8,w32_8);
              dsthi8 = _mm_add_epi32(dsthi8,w32_8);

              dstlo8 =  _mm_srai_epi32(dstlo8,6);
              dsthi8 =  _mm_srai_epi32(dsthi8,6);

              dstlo8 =  _mm_max_epi32(vbdmin8,dstlo8);
              dsthi8 =  _mm_max_epi32(vbdmin8,dsthi8);
              dstlo8 =  _mm_min_epi32(vbdmax8,dstlo8);
              dsthi8 =  _mm_min_epi32(vbdmax8,dsthi8);

              x8dst = _mm_packs_epi32(dstlo8,dsthi8);
            }
            else // x<=8
            {
              if (x==0)
                wl8=wl8start;
              else if (x==8)
                wl8=wl8start2;

              tmplo8 = _mm_mullo_epi16(x8left,wl8);  //wL * left
              tmphi8 = _mm_mulhi_epi16(x8left,wl8);  //wL * left
              __m128i leftlo8 = _mm_unpacklo_epi16(tmplo8,tmphi8);
              __m128i lefthi8 = _mm_unpackhi_epi16(tmplo8,tmphi8);

              tmplo8 = _mm_mullo_epi16(x8top,wt8);    // wT*top
              tmphi8 = _mm_mulhi_epi16(x8top,wt8);    // wT*top
              __m128i toplo8 = _mm_unpacklo_epi16(tmplo8,tmphi8);
              __m128i tophi8 = _mm_unpackhi_epi16(tmplo8,tmphi8);

              __m128i wX = _mm_sub_epi16(w64_8,wl8);
              wX = _mm_sub_epi16(wX,wt8);            // 64-wL-wT
              tmplo8 = _mm_mullo_epi16(x8dst,wX);    // 64-wL-wT*dst
              tmphi8 = _mm_mulhi_epi16(x8dst,wX);    // 64-wL-wT*dst
              __m128i dstlo8 = _mm_unpacklo_epi16(tmplo8,tmphi8);
              __m128i dsthi8 = _mm_unpackhi_epi16(tmplo8,tmphi8);

              dstlo8 = _mm_add_epi32(dstlo8,toplo8);
              dsthi8 = _mm_add_epi32(dsthi8,tophi8);
              dstlo8 = _mm_add_epi32(dstlo8,leftlo8);
              dsthi8 = _mm_add_epi32(dsthi8,lefthi8);
              dstlo8 = _mm_add_epi32(dstlo8,w32_8);
              dsthi8 = _mm_add_epi32(dsthi8,w32_8);

              dstlo8 =  _mm_srai_epi32(dstlo8,6);
              dsthi8 =  _mm_srai_epi32(dsthi8,6);

              dstlo8 =  _mm_max_epi32(vbdmin8,dstlo8);
              dsthi8 =  _mm_max_epi32(vbdmin8,dsthi8);
              dstlo8 =  _mm_min_epi32(vbdmax8,dstlo8);
              dsthi8 =  _mm_min_epi32(vbdmax8,dsthi8);

              x8dst = _mm_packs_epi32(dstlo8,dsthi8);
            }

            if( iWidth >= 8 )
              _mm_storeu_si128( (__m128i*) ( pDst + y * dstStride + x ), x8dst );
            else if( iWidth == 4 )
              _mm_storeu_si64( (__m128i*) ( pDst + y * dstStride + x ), x8dst );
            else if( iWidth == 2 )
              _mm_storeu_si32( (__m128i*) ( pDst + y * dstStride + x ), x8dst );
          }
        }
        else //wT =0
        {
          for( int x = 0; x < std::min( iWidth, 16 ); x += 8 )
          {
            if( x == 0 )
              wl8 = wl8start;
            else if( x == 8 )
              wl8 = wl8start2;

            __m128i x8dst;
            if( iWidth >= 8 )
              x8dst = _mm_loadu_si128( (const __m128i*)( pDst + y * dstStride + x ) );   // load dst
            else if( iWidth == 4 )
              x8dst = _mm_loadu_si64( (const __m128i*)( pDst + y * dstStride + x ) );    // load dst
            else if( iWidth == 2 )
              x8dst = _mm_loadu_si32( (const __m128i*)( pDst + y * dstStride + x ) );    // load dst
            else
              CHECK( true, "wrong iWidth in IntraPredSampleFilter_SIMD, only implemented for >=8, ==4, ==2" );


            tmplo8          = _mm_mullo_epi16( x8left, wl8 );   // wL * left
            tmphi8          = _mm_mulhi_epi16( x8left, wl8 );   // wL * left
            __m128i leftlo8 = _mm_unpacklo_epi16( tmplo8, tmphi8 );
            __m128i lefthi8 = _mm_unpackhi_epi16( tmplo8, tmphi8 );

            __m128i wX     = _mm_sub_epi16( w64_8, wl8 );
            tmplo8         = _mm_mullo_epi16( x8dst, wX );   // 64-wL-wT*dst
            tmphi8         = _mm_mulhi_epi16( x8dst, wX );   // 64-wL-wT*dst
            __m128i dstlo8 = _mm_unpacklo_epi16( tmplo8, tmphi8 );
            __m128i dsthi8 = _mm_unpackhi_epi16( tmplo8, tmphi8 );

            dstlo8 = _mm_add_epi32( dstlo8, leftlo8 );
            dsthi8 = _mm_add_epi32( dsthi8, lefthi8 );
            dstlo8 = _mm_add_epi32( dstlo8, w32_8 );
            dsthi8 = _mm_add_epi32( dsthi8, w32_8 );

            dstlo8 = _mm_srai_epi32( dstlo8, 6 );
            dsthi8 = _mm_srai_epi32( dsthi8, 6 );

            dstlo8 = _mm_max_epi32( vbdmin8, dstlo8 );
            dsthi8 = _mm_max_epi32( vbdmin8, dsthi8 );
            dstlo8 = _mm_min_epi32( vbdmax8, dstlo8 );
            dsthi8 = _mm_min_epi32( vbdmax8, dsthi8 );

            dstlo8 = _mm_packs_epi32( dstlo8, dsthi8 );

            if( iWidth >= 8 )
              _mm_storeu_si128( (__m128i*)( pDst + y * dstStride + x ), dstlo8 );
            else if( iWidth == 4 )
              _mm_storeu_si64( (__m128i*)( pDst + y * dstStride + x ), ( dstlo8 ) );
            else if( iWidth == 2 )
              _mm_storeu_si32( (__m128i*)( pDst + y * dstStride + x ), dstlo8 );
          }
        }
      }
    }
  }


#if USE_AVX2
  _mm256_zeroupper();
#endif
}

// Planar prediction for blocks at least 8 samples wide. The C code's horizontal and vertical terms are rearranged into
//   pred = ( ( ( W-1-x ) * left + ( x+1 ) * topRight ) * H + ( ( H-1-y ) * top + ( y+1 ) * bottomLeft ) * W + W * H )
//          >> ( 1 + log2W + log2H ),
// so that each of the two terms is one madd of a sample pair with a weight pair. The weights are at most 64 * 64 = 4096
// and the samples at most 1023, so the 32 bit sums cannot overflow.
template<X86_VEXT vext>
static void xPredIntraPlanarMadd_SIMD( const CPelBuf& pSrc, PelBuf& pDst )
{
  const int       width      = pDst.width;
  const int       height     = pDst.height;
  const int       log2W      = getLog2( width );
  const int       log2H      = getLog2( height );
  const int       finalShift = 1 + log2W + log2H;
  const ptrdiff_t stride     = pDst.stride;
  Pel*            pred       = pDst.buf;

  const int topRight   = pSrc.at( width + 1, 0 );
  const int bottomLeft = pSrc.at( 0, height + 1 );

  // per column: the weights ( ( W-1-x ) * H, ( x+1 ) * H ) of ( left, topRight ), and the samples ( top, bottomLeft )
  int16_t horWeights[2 * MAX_CU_SIZE];
  int16_t topPairs  [2 * MAX_CU_SIZE];
  for( int x = 0; x < width; x++ )
  {
    horWeights[2 * x]     = ( width - 1 - x ) << log2H;
    horWeights[2 * x + 1] = ( x + 1 ) << log2H;
    topPairs  [2 * x]     = pSrc.at( x + 1, 0 );
    topPairs  [2 * x + 1] = bottomLeft;
  }

#ifdef USE_AVX2
  if( vext >= AVX2 && width >= 16 )
  {
    const __m256i offset = _mm256_set1_epi32( 1 << ( log2W + log2H ) );

    for( int y = 0; y < height; y++, pred += stride )
    {
      // ( left, topRight ) and the weights ( ( H-1-y ) * W, ( y+1 ) * W ) of ( top, bottomLeft ), for the whole row
      const __m256i leftPair   = _mm256_set1_epi32( ( topRight << 16 ) | ( uint16_t ) pSrc.at( 0, y + 1 ) );
      const __m256i vertWeight = _mm256_set1_epi32( ( ( y + 1 ) << ( log2W + 16 ) ) | ( ( height - 1 - y ) << log2W ) );

      for( int x = 0; x < width; x += 16 )
      {
        __m256i lo = _mm256_madd_epi16( leftPair, _mm256_loadu_si256( ( const __m256i* ) &horWeights[2 * x] ) );
        __m256i hi = _mm256_madd_epi16( leftPair, _mm256_loadu_si256( ( const __m256i* ) &horWeights[2 * x + 16] ) );
        lo = _mm256_add_epi32( lo, _mm256_madd_epi16( _mm256_loadu_si256( ( const __m256i* ) &topPairs[2 * x] ),      vertWeight ) );
        hi = _mm256_add_epi32( hi, _mm256_madd_epi16( _mm256_loadu_si256( ( const __m256i* ) &topPairs[2 * x + 16] ), vertWeight ) );
        lo = _mm256_srai_epi32( _mm256_add_epi32( lo, offset ), finalShift );
        hi = _mm256_srai_epi32( _mm256_add_epi32( hi, offset ), finalShift );

        // packs works within the 128 bit lanes, the permutation restores the sample order
        const __m256i res = _mm256_permute4x64_epi64( _mm256_packs_epi32( lo, hi ), 0xd8 );
        _mm256_storeu_si256( ( __m256i* ) &pred[x], res );
      }
    }
    return;
  }
#endif

  const __m128i offset = _mm_set1_epi32( 1 << ( log2W + log2H ) );

  for( int y = 0; y < height; y++, pred += stride )
  {
    const __m128i leftPair   = _mm_set1_epi32( ( topRight << 16 ) | ( uint16_t ) pSrc.at( 0, y + 1 ) );
    const __m128i vertWeight = _mm_set1_epi32( ( ( y + 1 ) << ( log2W + 16 ) ) | ( ( height - 1 - y ) << log2W ) );

    for( int x = 0; x < width; x += 8 )
    {
      __m128i lo = _mm_madd_epi16( leftPair, _mm_loadu_si128( ( const __m128i* ) &horWeights[2 * x] ) );
      __m128i hi = _mm_madd_epi16( leftPair, _mm_loadu_si128( ( const __m128i* ) &horWeights[2 * x + 8] ) );
      lo = _mm_add_epi32( lo, _mm_madd_epi16( _mm_loadu_si128( ( const __m128i* ) &topPairs[2 * x] ),     vertWeight ) );
      hi = _mm_add_epi32( hi, _mm_madd_epi16( _mm_loadu_si128( ( const __m128i* ) &topPairs[2 * x + 8] ), vertWeight ) );
      lo = _mm_srai_epi32( _mm_add_epi32( lo, offset ), finalShift );
      hi = _mm_srai_epi32( _mm_add_epi32( hi, offset ), finalShift );

      _mm_storeu_si128( ( __m128i* ) &pred[x], _mm_packs_epi32( lo, hi ) );
    }
  }
}

/** Function for deriving planar intra prediction. This function derives the prediction samples for planar mode (intra coding).
 */
template< X86_VEXT vext>
void xPredIntraPlanar_SIMD( const CPelBuf &pSrc, PelBuf &pDst, const SPS& sps )
{
  if( pDst.width >= 8 )
  {
    xPredIntraPlanarMadd_SIMD<vext>( pSrc, pDst );
    return;
  }

  const uint32_t width      = pDst.width;
  const uint32_t height     = pDst.height;
  const uint32_t log2W      = getLog2( width );
  const uint32_t log2H      = getLog2( height );
  const uint32_t finalShift = 1 + log2W + log2H;
  const uint32_t offset     = 1 << (log2W + log2H);
  const ptrdiff_t stride    = pDst.stride;
  Pel*            pred      = pDst.buf;

  const Pel *ptrSrc =pSrc.buf;

  Pel tmp;
  int topRight = pSrc.at( width + 1, 0 );

  tmp=pSrc.at( 0, height+1 );
  const __m128i bottomLeft16 = _mm_set_epi16(tmp,tmp,tmp,tmp,tmp,tmp,tmp,tmp);
  const __m128i zero = _mm_setzero_si128();
  const __m128i eight = _mm_set_epi16(8,8,8,8,8,8,8,8);
  const __m128i offset32 = _mm_set_epi32(offset,offset,offset,offset);
  const __m128i vLog2W = _mm_cvtsi32_si128(log2W);
  const __m128i vLog2H = _mm_cvtsi32_si128(log2H);
  const __m128i vFinalShift = _mm_cvtsi32_si128(finalShift);

  for( int y = 0; y < height; y++)
  {
    int leftColumn  = pSrc.at( 0, y + 1 );
    int rightColumn = topRight - leftColumn;
    leftColumn = leftColumn * (1 << log2W);
    const __m128i leftColumn32 = _mm_set_epi32(leftColumn,leftColumn,leftColumn,leftColumn);
    const __m128i rightcolumn16 = _mm_set_epi16(rightColumn,rightColumn,rightColumn,rightColumn,rightColumn,rightColumn,rightColumn,rightColumn);
    const __m128i y16 = _mm_set_epi16(y+1,y+1,y+1,y+1,y+1,y+1,y+1,y+1);
          __m128i x16 = _mm_set_epi16(8,7,6,5,4,3,2,1);

    for( int x = 0; x < width; x+=8 )
    {
      //topRow[x] = pSrc.at( x + 1, 0 );
      __m128i topRow16 = _mm_loadu_si128 ((__m128i const *) (ptrSrc+(x+1)));
      //bottomRow[x] = bottomLeft - topRow[x];
      __m128i bottomRow16L = _mm_sub_epi16(bottomLeft16,topRow16);
      // (y+1)*bottomRow[x]
      __m128i  tmpH = _mm_mulhi_epi16(bottomRow16L,y16);
      __m128i tmpL = _mm_mullo_epi16(bottomRow16L,y16);
      bottomRow16L = _mm_unpacklo_epi16(tmpL,tmpH);
      __m128i bottomRow16H = _mm_unpackhi_epi16(tmpL,tmpH);

      // (topRow[x] topRow16H<< log2H)
      __m128i topRow32L = _mm_unpacklo_epi16(topRow16,zero);
      __m128i topRow32H = _mm_unpackhi_epi16(topRow16,zero);
      topRow32L = _mm_sll_epi32(topRow32L,vLog2H);
      topRow32H = _mm_sll_epi32(topRow32H,vLog2H);
      // vertPred    = (topRow[x] << log2H) + (y+1)*bottomRow[x];
      topRow32L = _mm_add_epi32(topRow32L,bottomRow16L);
      topRow32H = _mm_add_epi32(topRow32H,bottomRow16H);
      // horPred = leftColumn + (x+1)*rightColumn;
      tmpL = _mm_mullo_epi16(rightcolumn16,x16);
      tmpH = _mm_mulhi_epi16(rightcolumn16,x16);
      __m128i horpred32L = _mm_unpacklo_epi16(tmpL,tmpH);
      __m128i horpred32H = _mm_unpackhi_epi16(tmpL,tmpH);
      horpred32L = _mm_add_epi32(leftColumn32,horpred32L);
      horpred32H = _mm_add_epi32(leftColumn32,horpred32H);
      // pred[x]      = ( ( horPred << log2H ) + ( vertPred << log2W ) + offset ) >> finalShift;
      horpred32L = _mm_sll_epi32(horpred32L,vLog2H);
      horpred32H = _mm_sll_epi32(horpred32H,vLog2H);
      topRow32L = _mm_sll_epi32(topRow32L,vLog2W);
      topRow32H = _mm_sll_epi32(topRow32H,vLog2W);
      horpred32L = _mm_add_epi32(horpred32L,topRow32L);
      horpred32H = _mm_add_epi32(horpred32H,topRow32H);
      horpred32L = _mm_add_epi32(horpred32L,offset32);
      horpred32H = _mm_add_epi32(horpred32H,offset32);
      horpred32L = _mm_srl_epi32(horpred32L,vFinalShift);
      horpred32H = _mm_srl_epi32(horpred32H,vFinalShift);

      tmpL = _mm_packs_epi32(horpred32L,horpred32H);
      if (width>=8)
        _mm_storeu_si128(( __m128i * )(pred+y*stride+x), (tmpL) );
      else if (width==4)
        _mm_storeu_si64(( __m128i * )(pred+y*stride+x), (tmpL) );
      else if (width==2)
        _mm_storeu_si32(( __m128i * )(pred+y*stride+x),(tmpL) );
      else
        pred[y*stride+x]=(Pel)_mm_extract_epi16 (tmpL,0);

      x16 = _mm_add_epi16(x16,eight);
    }
  }
}

// one row of 8 MIP weights, widened to 16 bit
static ALWAYS_INLINE __m128i loadMipWeights8( const uint8_t* weight )
{
  return _mm_cvtepu8_epi16( _mm_loadl_epi64( (const __m128i*) weight ) );
}

template<X86_VEXT vext>
void MipMatrixMul_SIMD( Pel* const result, const Pel* const input, const uint8_t* matrix, const int inputSize, const int outputSize,
                        const bool skipFirstInput, const int offset, const int inputOffset, const int bitDepth )
{
  CHECKD( outputSize & 3, "MIP has 16 or 64 outputs" );
  CHECKD( inputSize != 4 && inputSize != 8, "MIP has 4 or 8 inputs" );

  const __m128i vOffset      = _mm_set1_epi32( offset );
  const __m128i vInputOffset = _mm_set1_epi32( inputOffset );
  const __m128i vMax         = _mm_set1_epi32( ( 1 << bitDepth ) - 1 );

  // The weights are at most 127 and the inputs differences of samples, so the 32 bit sums of madd cannot overflow.
  // Each madd multiplies a row of weights with the input and gives partial sums, which the hadds add up to one sum per
  // output, four outputs per step.
  __m128i vInput;
  if( inputSize == 4 )
  {
    // two rows of 4 weights per vector, so the input is duplicated
    const __m128i vInput4 = _mm_loadl_epi64( (const __m128i*) input );
    vInput = _mm_unpacklo_epi64( vInput4, vInput4 );
  }
  else
  {
    // with skipFirstInput the rows have 7 weights for input[1..7], the 8th input is set to 0
    vInput = _mm_loadu_si128( (const __m128i*) input );
    vInput = skipFirstInput ? _mm_srli_si128( vInput, 2 ) : vInput;
  }

  const int      rowLength = inputSize - ( skipFirstInput ? 1 : 0 );
  const uint8_t* weight    = matrix;

  for( int pos = 0; pos < outputSize; pos += 4, weight += 4 * rowLength )
  {
    __m128i vSum;
    if( rowLength == 4 )
    {
      const __m128i vWeights = _mm_loadu_si128( (const __m128i*) weight );
      const __m128i vRows01  = _mm_madd_epi16( _mm_cvtepu8_epi16( vWeights ), vInput );
      const __m128i vRows23  = _mm_madd_epi16( _mm_cvtepu8_epi16( _mm_srli_si128( vWeights, 8 ) ), vInput );
      vSum = _mm_hadd_epi32( vRows01, vRows23 );
    }
    else
    {
      // A row of 7 weights is loaded with the first weight of the next row, which meets the input 0. The last row of
      // the matrix is copied first, so that nothing behind the matrix is read.
      uint8_t lastRow[8] = { 0 };
      const uint8_t* row3 = weight + 3 * rowLength;
      if( rowLength == 7 && pos + 4 == outputSize )
      {
        memcpy( lastRow, row3, 7 );
        row3 = lastRow;
      }
      const __m128i vRow0 = _mm_madd_epi16( loadMipWeights8( weight ), vInput );
      const __m128i vRow1 = _mm_madd_epi16( loadMipWeights8( weight + rowLength ), vInput );
      const __m128i vRow2 = _mm_madd_epi16( loadMipWeights8( weight + 2 * rowLength ), vInput );
      const __m128i vRow3 = _mm_madd_epi16( loadMipWeights8( row3 ), vInput );
      vSum = _mm_hadd_epi32( _mm_hadd_epi32( vRow0, vRow1 ), _mm_hadd_epi32( vRow2, vRow3 ) );
    }

    __m128i vResult = _mm_add_epi32( _mm_srai_epi32( _mm_add_epi32( vSum, vOffset ), MIP_SHIFT_MATRIX ), vInputOffset );
    vResult = _mm_min_epi32( _mm_max_epi32( vResult, _mm_setzero_si128() ), vMax );
    _mm_storel_epi64( (__m128i*) &result[pos], _mm_packs_epi32( vResult, vResult ) );
  }
}

// Repeats each lane of v upsmpFactor times, in the vectors out: all 8 lanes for the factors 2, 4 and 8, the first 4
// lanes for the factor 16 (two vectors per lane), which only occurs with 4 reduced samples (blocks 64 wide and 4 high).
static ALWAYS_INLINE void repeatLanes( const __m128i v, const int upsmpFactor, __m128i out[8] )
{
  const __m128i vLo = _mm_unpacklo_epi16( v, v );
  const __m128i vHi = _mm_unpackhi_epi16( v, v );
  if( upsmpFactor == 2 )
  {
    out[0] = vLo;
    out[1] = vHi;
    return;
  }

  const __m128i v4[4] = { _mm_unpacklo_epi32( vLo, vLo ), _mm_unpackhi_epi32( vLo, vLo ), _mm_unpacklo_epi32( vHi, vHi ), _mm_unpackhi_epi32( vHi, vHi ) };
  if( upsmpFactor == 4 )
  {
    for( int i = 0; i < 4; i++ )
    {
      out[i] = v4[i];
    }
    return;
  }

  // each of the first 4 lanes in a whole vector
  __m128i v8[4];
  for( int i = 0; i < 2; i++ )
  {
    v8[2 * i    ] = _mm_unpacklo_epi64( v4[i], v4[i] );
    v8[2 * i + 1] = _mm_unpackhi_epi64( v4[i], v4[i] );
  }
  if( upsmpFactor == 16 )
  {
    for( int i = 0; i < 4; i++ )
    {
      out[2 * i] = out[2 * i + 1] = v8[i];
    }
    return;
  }

  for( int i = 0; i < 4; i++ )
  {
    out[i] = v8[i];
  }
  for( int i = 2; i < 4; i++ )
  {
    out[2 * i    ] = _mm_unpacklo_epi64( v4[i], v4[i] );
    out[2 * i + 1] = _mm_unpackhi_epi64( v4[i], v4[i] );
  }
}

template<X86_VEXT vext>
void MipUpsampleHor_SIMD( Pel* const dst, const ptrdiff_t dstStride, const Pel* const src, const Pel* const bndry,
                          const int bndryStep, const int reducedSize, const int upsmpFactor )
{
  CHECKD( upsmpFactor != 2 && upsmpFactor != 4 && upsmpFactor != 8 && upsmpFactor != 16, "MIP upsamples by 2, 4, 8 or 16" );
  CHECKD( reducedSize != 4 && reducedSize != 8, "MIP predicts 4x4 or 8x8 samples" );
  CHECKD( reducedSize * upsmpFactor > 64, "MIP blocks are at most 64 wide" );

  // As in predictionUpsampling1D(), the i-th of the upsmpFactor outputs between the samples 'before' and 'behind' is
  // ( before * upsmpFactor + rounding + ( i + 1 ) * ( behind - before ) ) >> log2( upsmpFactor ), computed in 16 bit
  // lanes, which wrap exactly like the 16 bit running sum of the C code.
  const int     log2Factor  = getLog2( upsmpFactor );
  const __m128i vRounding   = _mm_set1_epi16( 1 << ( log2Factor - 1 ) );
  const __m128i vMultiplier = upsmpFactor == 2 ? _mm_setr_epi16( 1, 2, 1, 2, 1, 2, 1, 2 )
                            : upsmpFactor == 4 ? _mm_setr_epi16( 1, 2, 3, 4, 1, 2, 3, 4 )
                                               : _mm_setr_epi16( 1, 2, 3, 4, 5, 6, 7, 8 );
  // with the factor 16, every second output vector holds the outputs 9..16 of its pair of samples
  const __m128i vMultiplier9To16 = _mm_setr_epi16( 9, 10, 11, 12, 13, 14, 15, 16 );
  const int     numOutputVectors = reducedSize * upsmpFactor / 8;

  for( int k = 0; k < reducedSize; k++ )
  {
    const __m128i vBehind = reducedSize == 8 ? _mm_loadu_si128( (const __m128i*) &src[k * reducedSize] )
                                             : _mm_loadl_epi64( (const __m128i*) &src[k * reducedSize] );
    const __m128i vBefore = _mm_insert_epi16( _mm_slli_si128( vBehind, 2 ), bndry[k * bndryStep + bndryStep - 1], 0 );
    const __m128i vDiff   = _mm_sub_epi16( vBehind, vBefore );
    const __m128i vScaled = _mm_add_epi16( _mm_sll_epi16( vBefore, _mm_cvtsi32_si128( log2Factor ) ), vRounding );

    __m128i vScaledRep[8];
    __m128i vDiffRep  [8];
    repeatLanes( vScaled, upsmpFactor, vScaledRep );
    repeatLanes( vDiff,   upsmpFactor, vDiffRep );

    Pel* const dstLine = dst + k * dstStride;
    for( int i = 0; i < numOutputVectors; i++ )
    {
      const __m128i vMult = upsmpFactor == 16 && ( i & 1 ) ? vMultiplier9To16 : vMultiplier;
      const __m128i vOut  = _mm_sra_epi16( _mm_add_epi16( vScaledRep[i], _mm_mullo_epi16( vDiffRep[i], vMult ) ), _mm_cvtsi32_si128( log2Factor ) );
      _mm_storeu_si128( (__m128i*) &dstLine[8 * i], vOut );
    }
  }
}

template< X86_VEXT vext>
void GetLumaRecPixel420SIMD (const int width,const int height, const Pel* pRecSrc0,const ptrdiff_t iRecStride,Pel* pDst0,const ptrdiff_t iDstStride)
{
#ifdef USE_AVX2
  if( ( width & 15 ) == 0 )    // width>=16
//  if( 0 )    // width>=16
  {
    __m256i vzero = _mm256_set1_epi8(0);
    __m256i vfour = _mm256_set1_epi32(4);
    for( int y = 0; y < height; y++ )
    {
      for( int x = 0; x < width; x += 16 )
      {
        int x2=x<<1;
        __m256i vsrc_l = _mm256_loadu_si256((__m256i*)&pRecSrc0[x2-1]);      // -1 0 1 2 3 4 5 6
        __m256i vsrc = _mm256_loadu_si256((__m256i*)&pRecSrc0[x2]);          // 0 1 2 3 4 5 6 7

        __m256i vsrc01 = _mm256_blend_epi16(vzero,vsrc_l,0x55);      // -1 1 3 5  32 Bit
        __m256i vsrc0 = _mm256_blend_epi16(vzero,vsrc,0x55);      // 0 2 4 6  32 Bit
        __m256i vsrc10 = _mm256_blend_epi16(vzero,vsrc,0xAA);      // 1 3 5 7 32 Bit
        vsrc10 = _mm256_srli_epi32(vsrc10,16);      // 1 3 5 7 32 Bit
        vsrc0 =  _mm256_slli_epi32 (vsrc0,1);      // 0  2 4 6 *2

        vsrc0 =  _mm256_add_epi32(vsrc0,vsrc10);
        __m256i vdst0 = _mm256_add_epi32(vsrc0,vsrc01);   // dst 0 1 2 3 32 Bit, untere Zeile fehlt noch

        vsrc_l = _mm256_loadu_si256((__m256i*)&pRecSrc0[x2 +15]);      // 7 8 9 10 11 12 13 14
        vsrc = _mm256_loadu_si256((__m256i*)&pRecSrc0[x2 + 16 ]);          // 8 9 10 11 12 13 14 15

        x2+= (int)iRecStride;

        vsrc01 = _mm256_blend_epi16(vzero,vsrc_l,0x55);
        vsrc0 = _mm256_blend_epi16(vzero,vsrc,0x55);
        vsrc10 = _mm256_blend_epi16(vzero,vsrc,0xAA);
        vsrc10 = _mm256_srli_epi32(vsrc10,16);      // 1 3 5 7 32 Bit
        vsrc0 =  _mm256_slli_epi32 (vsrc0,1);      // 0  2 4 6 *2

        vsrc0 =  _mm256_add_epi32(vsrc0,vsrc10);
        __m256i vdst1 = _mm256_add_epi32(vsrc0,vsrc01);   // dst 4 5 6 7 32 Bit, untere Zeile fehlt noch

        // jetzt die nächste Zeile dazu
        vsrc_l = _mm256_loadu_si256((__m256i*)&pRecSrc0[x2-1]);      // -1 0 1 2 3 4 5 6
        vsrc = _mm256_loadu_si256((__m256i*)&pRecSrc0[x2]);          // 0 1 2 3 4 5 6 7

        vsrc01 = _mm256_blend_epi16(vzero,vsrc_l,0x55);      // -1 1 3 5  32 Bit
        vsrc0 = _mm256_blend_epi16(vzero,vsrc,0x55);      // 0 2 4 6  32 Bit
        vsrc10 = _mm256_blend_epi16(vzero,vsrc,0xAA);      // 1 3 5 7 32 Bit
        vsrc10 = _mm256_srli_epi32(vsrc10,16);      // 1 3 5 7 32 Bit
        vsrc0 =  _mm256_slli_epi32 (vsrc0,1);      // 0  2 4 6 *2

        vsrc0 =  _mm256_add_epi32(vsrc0,vsrc10);
        __m256i vdst01 = _mm256_add_epi32(vsrc0,vsrc01);   // dst 0 1 2 3 32 Bit, untere Zeile

        vsrc_l = _mm256_loadu_si256((__m256i*)&pRecSrc0[x2 + 15]);      // 7 8 9 10 11 12 13 14
        vsrc = _mm256_loadu_si256((__m256i*)&pRecSrc0[x2 + 16 ]);          // 8 9 10 11 12 13 14 15

        vsrc01 = _mm256_blend_epi16(vzero,vsrc_l,0x55);
        vsrc0 = _mm256_blend_epi16(vzero,vsrc,0x55);
        vsrc10 = _mm256_blend_epi16(vzero,vsrc,0xAA);
        vsrc10 = _mm256_srli_epi32(vsrc10,16);      // 1 3 5 7 32 Bit
        vsrc0 =  _mm256_slli_epi32 (vsrc0,1);      // 0  2 4 6 *2

        vsrc0 =  _mm256_add_epi32(vsrc0,vsrc10);
        __m256i vdst11 = _mm256_add_epi32(vsrc0,vsrc01);   // dst 4 5 6 7 32 Bit, untere Zeile

        vdst0 = _mm256_add_epi32(vdst0,vdst01);
        vdst1 = _mm256_add_epi32(vdst1,vdst11);
        vdst0 =  _mm256_add_epi32(vdst0,vfour);
        vdst1 =  _mm256_add_epi32(vdst1,vfour);
        vdst0 = _mm256_srli_epi32(vdst0,3);
        vdst1 = _mm256_srli_epi32(vdst1,3);
        vdst0 = _mm256_packus_epi32 (vdst0,vdst1);   // 16 bit
        vdst0 = _mm256_permute4x64_epi64(vdst0,0xd8);

        _mm256_storeu_si256((__m256i*)&pDst0[x], vdst0);
        //        _mm_storeu_si128((__m128i*)&pDstTmp[x], vdst0);
      }
      pDst0 += iDstStride;
      pRecSrc0 += (iRecStride<<1);
    }
  }
  else
#endif
    if( ( width & 7 ) == 0 )    // width>=8
    {
      __m128i vzero = _mm_set1_epi8(0);
      __m128i vfour = _mm_set1_epi32(4);


      for( int y = 0; y < height; y++ )
      {

        for( int x = 0; x < width; x += 8 )
        {
          int x2=x<<1;
          __m128i vsrc_l = _mm_loadu_si128((__m128i*)&pRecSrc0[x2-1]);      // -1 0 1 2 3 4 5 6
          __m128i vsrc = _mm_loadu_si128((__m128i*)&pRecSrc0[x2]);          // 0 1 2 3 4 5 6 7

          __m128i vsrc01 = _mm_blend_epi16(vzero,vsrc_l,0x55);      // -1 1 3 5  32 Bit
          __m128i vsrc0 = _mm_blend_epi16(vzero,vsrc,0x55);      // 0 2 4 6  32 Bit
          __m128i vsrc10 = _mm_blend_epi16(vzero,vsrc,0xAA);      // 1 3 5 7 32 Bit
          vsrc10 = _mm_srli_epi32(vsrc10,16);      // 1 3 5 7 32 Bit
          vsrc0 =  _mm_slli_epi32 (vsrc0,1);      // 0  2 4 6 *2

          vsrc0 =  _mm_add_epi32(vsrc0,vsrc10);
          __m128i vdst0 = _mm_add_epi32(vsrc0,vsrc01);   // dst 0 1 2 3 32 Bit, untere Zeile fehlt noch

          vsrc_l = _mm_loadu_si128((__m128i*)&pRecSrc0[x2 +7]);      // 7 8 9 10 11 12 13 14
          vsrc = _mm_loadu_si128((__m128i*)&pRecSrc0[x2 + 8 ]);          // 8 9 10 11 12 13 14 15

          x2+=(int)iRecStride;

          vsrc01 = _mm_blend_epi16(vzero,vsrc_l,0x55);
          vsrc0 = _mm_blend_epi16(vzero,vsrc,0x55);
          vsrc10 = _mm_blend_epi16(vzero,vsrc,0xAA);
          vsrc10 = _mm_srli_epi32(vsrc10,16);      // 1 3 5 7 32 Bit
          vsrc0 =  _mm_slli_epi32 (vsrc0,1);      // 0  2 4 6 *2

          vsrc0 =  _mm_add_epi32(vsrc0,vsrc10);
          __m128i vdst1 = _mm_add_epi32(vsrc0,vsrc01);   // dst 4 5 6 7 32 Bit, untere Zeile fehlt noch

          // jetzt die nächste Zeile dazu
          vsrc_l = _mm_loadu_si128((__m128i*)&pRecSrc0[x2-1]);      // -1 0 1 2 3 4 5 6
          vsrc = _mm_loadu_si128((__m128i*)&pRecSrc0[x2]);          // 0 1 2 3 4 5 6 7

          vsrc01 = _mm_blend_epi16(vzero,vsrc_l,0x55);      // -1 1 3 5  32 Bit
          vsrc0 = _mm_blend_epi16(vzero,vsrc,0x55);      // 0 2 4 6  32 Bit
          vsrc10 = _mm_blend_epi16(vzero,vsrc,0xAA);      // 1 3 5 7 32 Bit
          vsrc10 = _mm_srli_epi32(vsrc10,16);      // 1 3 5 7 32 Bit
          vsrc0 =  _mm_slli_epi32 (vsrc0,1);      // 0  2 4 6 *2

          vsrc0 =  _mm_add_epi32(vsrc0,vsrc10);
          __m128i vdst01 = _mm_add_epi32(vsrc0,vsrc01);   // dst 0 1 2 3 32 Bit, untere Zeile

          vsrc_l = _mm_loadu_si128((__m128i*)&pRecSrc0[x2 + 7]);      // 7 8 9 10 11 12 13 14
          vsrc = _mm_loadu_si128((__m128i*)&pRecSrc0[x2 + 8 ]);          // 8 9 10 11 12 13 14 15

          vsrc01 = _mm_blend_epi16(vzero,vsrc_l,0x55);
          vsrc0 = _mm_blend_epi16(vzero,vsrc,0x55);
          vsrc10 = _mm_blend_epi16(vzero,vsrc,0xAA);
          vsrc10 = _mm_srli_epi32(vsrc10,16);      // 1 3 5 7 32 Bit
          vsrc0 =  _mm_slli_epi32 (vsrc0,1);      // 0  2 4 6 *2

          vsrc0 =  _mm_add_epi32(vsrc0,vsrc10);
          __m128i vdst11 = _mm_add_epi32(vsrc0,vsrc01);   // dst 4 5 6 7 32 Bit, untere Zeile

          vdst0 = _mm_add_epi32(vdst0,vdst01);
          vdst1 = _mm_add_epi32(vdst1,vdst11);
          vdst0 =  _mm_add_epi32(vdst0,vfour);
          vdst1 =  _mm_add_epi32(vdst1,vfour);
          vdst0 = _mm_srli_epi32(vdst0,3);
          vdst1 = _mm_srli_epi32(vdst1,3);
          vdst0 = _mm_packus_epi32 (vdst0,vdst1);   // 16 bit

          _mm_storeu_si128((__m128i*)&pDst0[x], vdst0);
          //        _mm_storeu_si128((__m128i*)&pDstTmp[x], vdst0);
        }
        pDst0 += iDstStride;
        pRecSrc0 += (iRecStride<<1);
      }
    }
    else     // width<=4
    {
      __m128i vzero = _mm_set1_epi8(0);
      __m128i vfour = _mm_set1_epi32(4);

      for( int y = 0; y < height; y++ )
      {
        __m128i vsrc_l = _mm_loadu_si128((__m128i*)&pRecSrc0[-1]);      // -1 0 1 2 3 4 5 6
        __m128i vsrc = _mm_loadu_si128((__m128i*)&pRecSrc0[0]);          // 0 1 2 3 4 5 6 7

        __m128i vsrc01 = _mm_blend_epi16(vzero,vsrc_l,0x55);      // -1 1 3 5  32 Bit
        __m128i vsrc0 = _mm_blend_epi16(vzero,vsrc,0x55);      // 0 2 4 6  32 Bit
        __m128i vsrc10 = _mm_blend_epi16(vzero,vsrc,0xAA);      // 1 3 5 7 32 Bit
        vsrc10 = _mm_srli_epi32(vsrc10,16);      // 1 3 5 7 32 Bit
        vsrc0 =  _mm_slli_epi32 (vsrc0,1);      // 0  2 4 6 *2

        vsrc0 =  _mm_add_epi32(vsrc0,vsrc10);
        __m128i vdst0 = _mm_add_epi32(vsrc0,vsrc01);   // dst 0 1 2 3 32 Bit, untere Zeile fehlt noch

        // jetzt die nächste Zeile dazu
        vsrc_l = _mm_loadu_si128((__m128i*)&pRecSrc0[iRecStride-1]);      // -1 0 1 2 3 4 5 6
        vsrc = _mm_loadu_si128((__m128i*)&pRecSrc0[iRecStride]);          // 0 1 2 3 4 5 6_mm_storeu_si32 7

        vsrc01 = _mm_blend_epi16(vzero,vsrc_l,0x55);      // -1 1 3 5  32 Bit
        vsrc0 = _mm_blend_epi16(vzero,vsrc,0x55);      // 0 2 4 6  32 Bit
        vsrc10 = _mm_blend_epi16(vzero,vsrc,0xAA);      // 1 3 5 7 32 Bit
        vsrc10 = _mm_srli_epi32(vsrc10,16);      // 1 3 5 7 32 Bit
        vsrc0 =  _mm_slli_epi32 (vsrc0,1);      // 0  2 4 6 *2

        vsrc0 =  _mm_add_epi32(vsrc0,vsrc10);
        __m128i vdst01 = _mm_add_epi32(vsrc0,vsrc01);   // dst 0 1 2 3 32 Bit, untere Zeile


        vdst0 = _mm_add_epi32(vdst0,vdst01);
        vdst0 =  _mm_add_epi32(vdst0,vfour);
        vdst0 = _mm_srli_epi32(vdst0,3);
        vdst0 = _mm_packus_epi32 (vdst0,vdst0);   // 16 bit

        if (width==4)
          _mm_storeu_si64(( __m128i * )&pDst0[0], (vdst0) );
        else if (width==2)
          _mm_storeu_si32(( __m128i * )&pDst0[0], (vdst0) );
        else
        {
          int tmp = _mm_cvtsi128_si32(vdst0);
          pDst0[0] = (Pel) tmp;
        }

        pDst0 += iDstStride;
        pRecSrc0 += (iRecStride<<1);
      }
    }
}

// The collocated 4:2:0 downsampling ( above + left + 4 * center + right + below + 4 ) >> 3 of 4 outputs, as 32 bit
// values. 'center' points to the luma sample of the first output. In a row loaded at the center sample, the even lanes
// hold the center samples and the odd lanes their right neighbours, so one madd gives 4 * center + right. The rows
// loaded one sample to the left, one line above and one line below hold the other three taps in their even lanes; their
// 16 bit sum cannot overflow for samples of up to 13 bits, and a second madd with the weights ( 1, 0 ) keeps only the
// even lanes of that sum.
static ALWAYS_INLINE __m128i downsampleCollocated420x4( const Pel* const center, const ptrdiff_t stride )
{
  const __m128i vCenterRight = _mm_loadu_si128( (const __m128i*) center );
  const __m128i vLeft        = _mm_loadu_si128( (const __m128i*) ( center - 1 ) );
  const __m128i vAbove       = _mm_loadu_si128( (const __m128i*) ( center - stride ) );
  const __m128i vBelow       = _mm_loadu_si128( (const __m128i*) ( center + stride ) );
  const __m128i vOtherTaps   = _mm_add_epi16( _mm_add_epi16( vLeft, vAbove ), vBelow );

  const __m128i vSum = _mm_add_epi32( _mm_madd_epi16( vCenterRight, _mm_set1_epi32( 0x00010004 ) ),
                                      _mm_madd_epi16( vOtherTaps, _mm_set1_epi32( 0x00000001 ) ) );
  return _mm_srai_epi32( _mm_add_epi32( vSum, _mm_set1_epi32( 4 ) ), 3 );
}

#ifdef USE_AVX2
// The same as downsampleCollocated420x4() for 8 outputs.
static ALWAYS_INLINE __m256i downsampleCollocated420x8_AVX2( const Pel* const center, const ptrdiff_t stride )
{
  const __m256i vCenterRight = _mm256_loadu_si256( (const __m256i*) center );
  const __m256i vLeft        = _mm256_loadu_si256( (const __m256i*) ( center - 1 ) );
  const __m256i vAbove       = _mm256_loadu_si256( (const __m256i*) ( center - stride ) );
  const __m256i vBelow       = _mm256_loadu_si256( (const __m256i*) ( center + stride ) );
  const __m256i vOtherTaps   = _mm256_add_epi16( _mm256_add_epi16( vLeft, vAbove ), vBelow );

  const __m256i vSum = _mm256_add_epi32( _mm256_madd_epi16( vCenterRight, _mm256_set1_epi32( 0x00010004 ) ),
                                         _mm256_madd_epi16( vOtherTaps, _mm256_set1_epi32( 0x00000001 ) ) );
  return _mm256_srai_epi32( _mm256_add_epi32( vSum, _mm256_set1_epi32( 4 ) ), 3 );
}
#endif

template<X86_VEXT vext>
void GetLumaRecPixel420CollocatedSIMD( const int width, const int height, const Pel* pRecSrc0, const ptrdiff_t iRecStride, Pel* pDst0, const ptrdiff_t iDstStride )
{
  for( int y = 0; y < height; y++ )
  {
    int x = 0;
#ifdef USE_AVX2
    for( ; x + 16 <= width; x += 16 )
    {
      const __m256i vLo = downsampleCollocated420x8_AVX2( pRecSrc0 + 2 * x, iRecStride );
      const __m256i vHi = downsampleCollocated420x8_AVX2( pRecSrc0 + 2 * x + 16, iRecStride );
      // packs works within the 128 bit lanes, the permutation restores the order of the outputs
      _mm256_storeu_si256( (__m256i*) &pDst0[x], _mm256_permute4x64_epi64( _mm256_packs_epi32( vLo, vHi ), 0xD8 ) );
    }
#endif
    for( ; x + 8 <= width; x += 8 )
    {
      const __m128i vLo = downsampleCollocated420x4( pRecSrc0 + 2 * x, iRecStride );
      const __m128i vHi = downsampleCollocated420x4( pRecSrc0 + 2 * x + 8, iRecStride );
      _mm_storeu_si128( (__m128i*) &pDst0[x], _mm_packs_epi32( vLo, vHi ) );
    }
    if( x + 4 <= width )
    {
      const __m128i vOut = downsampleCollocated420x4( pRecSrc0 + 2 * x, iRecStride );
      _mm_storel_epi64( (__m128i*) &pDst0[x], _mm_packs_epi32( vOut, vOut ) );
      x += 4;
    }
    for( ; x < width; x++ )
    {
      const Pel* center = pRecSrc0 + 2 * x;
      pDst0[x] = ( center[-iRecStride] + center[-1] + 4 * center[0] + center[1] + center[iRecStride] + 4 ) >> 3;
    }

    pDst0    += iDstStride;
    pRecSrc0 += 2 * iRecStride;
  }
}

// the luma columns -3..0 of two rows, one per 64 bit half
static ALWAYS_INLINE __m128i loadLumaLeftColumns( const Pel* const row0, const Pel* const row1 )
{
  // clear lane 3 (column 0): it has weight 0 and may be uninitialised
  const __m128i vCols = _mm_unpacklo_epi64( _mm_loadl_epi64( (const __m128i*) row0 ), _mm_loadl_epi64( (const __m128i*) row1 ) );
  return _mm_and_si128( vCols, _mm_setr_epi16( -1, -1, -1, 0, -1, -1, -1, 0 ) );
}

template<X86_VEXT vext>
void GetLumaRecPixel420Left_SIMD( const int height, const Pel* pRecSrc0, const ptrdiff_t iRecStride, Pel* pDst, const ptrdiff_t iDstStride, const bool collocated )
{
  // Each output needs the luma columns -3..-1 of two rows (6-tap) or of three rows (collocated). A 4 sample load from
  // column -3 of a row holds them in its first three lanes. madd with the weights of the lanes and hadd give one sum
  // per output, 4 outputs per step.
  const __m128i vWeights      = collocated ? _mm_setr_epi16( 1, 4, 1, 0, 1, 4, 1, 0 ) : _mm_setr_epi16( 1, 2, 1, 0, 1, 2, 1, 0 );
  const __m128i vWeightsAbove = _mm_setr_epi16( 0, 1, 0, 0, 0, 1, 0, 0 );   // collocated: the rows above and below
  const ptrdiff_t stride      = iRecStride;
  const Pel*      src         = pRecSrc0 - 3;

  int y = 0;
  for( ; y + 4 <= height; y += 4, src += 8 * stride )
  {
    __m128i vSums[2];
    for( int k = 0; k < 2; k++ )
    {
      // the outputs y + 2k and y + 2k + 1
      const Pel* row0 = src + 4 * k * stride;
      const Pel* row1 = row0 + 2 * stride;
      const __m128i vCenter = loadLumaLeftColumns( row0, row1 );
      const __m128i vBelow  = loadLumaLeftColumns( row0 + stride, row1 + stride );
      if( collocated )
      {
        const __m128i vAbove = loadLumaLeftColumns( row0 - stride, row1 - stride );
        vSums[k] = _mm_add_epi32( _mm_madd_epi16( vCenter, vWeights ), _mm_madd_epi16( _mm_add_epi16( vAbove, vBelow ), vWeightsAbove ) );
      }
      else
      {
        vSums[k] = _mm_madd_epi16( _mm_add_epi16( vCenter, vBelow ), vWeights );
      }
    }

    __m128i vOut = _mm_hadd_epi32( vSums[0], vSums[1] );
    vOut = _mm_srai_epi32( _mm_add_epi32( vOut, _mm_set1_epi32( 4 ) ), 3 );
    pDst[0]              = (Pel) _mm_extract_epi32( vOut, 0 );
    pDst[    iDstStride] = (Pel) _mm_extract_epi32( vOut, 1 );
    pDst[2 * iDstStride] = (Pel) _mm_extract_epi32( vOut, 2 );
    pDst[3 * iDstStride] = (Pel) _mm_extract_epi32( vOut, 3 );
    pDst += 4 * iDstStride;
  }

  for( ; y < height; y++, src += 2 * stride, pDst += iDstStride )
  {
    const Pel* center = src + 1;
    pDst[0] = collocated ? ( center[-stride] + center[-1] + 4 * center[0] + center[1] + center[stride] + 4 ) >> 3
                         : ( 2 * center[0] + center[-1] + center[1] + 2 * center[stride] + center[stride - 1] + center[stride + 1] + 4 ) >> 3;
  }
}

// Pure vertical prediction with PDPC, see IntraPredHorVerPdpcCore().
// The PDPC term ( wL * ( left - topLeft ) + 32 ) >> 6 is computed exactly by _mm_mulhrs_epi16( left - topLeft, wL << 9 ),
// and it can be added to the reference sample afterwards, because the reference sample is weighted by 64. Samples
// beyond the PDPC length get the weight 0, which leaves the reference sample unchanged, as the copy in the C code does.
template<X86_VEXT vext>
void IntraPredHorVerPdpc_SIMD( Pel* pDst, const ptrdiff_t dstStride, const Pel* refMain, const Pel* refSide, const int width, const int height, const int scale, const Pel topLeft, const ClpRng& clpRng )
{
  const int numWeighted = std::min( 3 << scale, width );
  CHECKD( numWeighted > 32, "PDPC weights do not fit" );

  // wL << 9, at most 32 << 9 = 16384, which fits the signed 16 bit operand of mulhrs
  int16_t weights[32] = { 0 };
  for( int x = 0; x < numWeighted; x++ )
  {
    weights[x] = ( 32 >> std::min( 31, ( x << 1 ) >> scale ) ) << 9;
  }

  const Pel* ref = refMain + 1;

#ifdef USE_AVX2
  if( vext >= AVX2 && width >= 16 )
  {
    const __m256i vmin = _mm256_set1_epi16( clpRng.min() );
    const __m256i vmax = _mm256_set1_epi16( clpRng.max() );

    for( int y = 0; y < height; y++ )
    {
      const __m256i diff = _mm256_set1_epi16( refSide[y + 1] - topLeft );
      Pel*          line = pDst + y * dstStride;

      for( int x = 0; x < width; x += 16 )
      {
        __m256i val = _mm256_loadu_si256( ( const __m256i* ) &ref[x] );
        if( x < numWeighted )
        {
          val = _mm256_add_epi16( val, _mm256_mulhrs_epi16( diff, _mm256_loadu_si256( ( const __m256i* ) &weights[x] ) ) );
          val = _mm256_min_epi16( _mm256_max_epi16( val, vmin ), vmax );
        }
        _mm256_storeu_si256( ( __m256i* ) &line[x], val );
      }
    }
    return;
  }
#endif

  const __m128i vmin = _mm_set1_epi16( clpRng.min() );
  const __m128i vmax = _mm_set1_epi16( clpRng.max() );

  if( width >= 8 )
  {
    for( int y = 0; y < height; y++ )
    {
      const __m128i diff = _mm_set1_epi16( refSide[y + 1] - topLeft );
      Pel*          line = pDst + y * dstStride;

      for( int x = 0; x < width; x += 8 )
      {
        __m128i val = _mm_loadu_si128( ( const __m128i* ) &ref[x] );
        if( x < numWeighted )
        {
          val = _mm_add_epi16( val, _mm_mulhrs_epi16( diff, _mm_loadu_si128( ( const __m128i* ) &weights[x] ) ) );
          val = _mm_min_epi16( _mm_max_epi16( val, vmin ), vmax );
        }
        _mm_storeu_si128( ( __m128i* ) &line[x], val );
      }
    }
  }
  else
  {
    CHECKD( width != 4, "unsupported block width" );

    const __m128i vweights = _mm_loadl_epi64( ( const __m128i* ) weights );
    const __m128i vref     = _mm_loadl_epi64( ( const __m128i* ) ref );

    for( int y = 0; y < height; y++ )
    {
      const __m128i diff = _mm_set1_epi16( refSide[y + 1] - topLeft );

      __m128i val = _mm_add_epi16( vref, _mm_mulhrs_epi16( diff, vweights ) );
      val         = _mm_min_epi16( _mm_max_epi16( val, vmin ), vmax );
      _mm_storel_epi64( ( __m128i* ) ( pDst + y * dstStride ), val );
    }
  }
}

// ( wMerge * merge + wIntra * intra + 2 ) >> 2 for 4 samples as 32 bit values: madd of interleaved
// ( merge, intra ) sample pairs with the ( wMerge, wIntra ) weight pairs.
static ALWAYS_INLINE __m128i ciipBlend4( const __m128i vMergeIntra, const __m128i vWeights )
{
  return _mm_srai_epi32( _mm_add_epi32( _mm_madd_epi16( vMergeIntra, vWeights ), _mm_set1_epi32( 2 ) ), 2 );
}

template<X86_VEXT vext>
void CiipBlend_SIMD( Pel* dst, const ptrdiff_t dstStride, const Pel* intraPred, const ptrdiff_t intraStride, const int width, const int height, const int wMerge, const int wIntra )
{
  CHECKD( width & 3, "CIIP blocks are a multiple of 4 samples wide" );

  const __m128i vWeights = _mm_set1_epi32( ( wIntra << 16 ) | wMerge );
#ifdef USE_AVX2
  const __m256i vWeights256 = _mm256_set1_epi32( ( wIntra << 16 ) | wMerge );
#endif

  for( int y = 0; y < height; y++, dst += dstStride, intraPred += intraStride )
  {
    int x = 0;
#ifdef USE_AVX2
    for( ; x + 16 <= width; x += 16 )
    {
      const __m256i vMerge = _mm256_loadu_si256( (const __m256i*) &dst[x] );
      const __m256i vIntra = _mm256_loadu_si256( (const __m256i*) &intraPred[x] );
      // the unpacks and the pack work within the 128 bit lanes, so the outputs stay in order
      __m256i vLo = _mm256_madd_epi16( _mm256_unpacklo_epi16( vMerge, vIntra ), vWeights256 );
      __m256i vHi = _mm256_madd_epi16( _mm256_unpackhi_epi16( vMerge, vIntra ), vWeights256 );
      vLo = _mm256_srai_epi32( _mm256_add_epi32( vLo, _mm256_set1_epi32( 2 ) ), 2 );
      vHi = _mm256_srai_epi32( _mm256_add_epi32( vHi, _mm256_set1_epi32( 2 ) ), 2 );
      _mm256_storeu_si256( (__m256i*) &dst[x], _mm256_packs_epi32( vLo, vHi ) );
    }
#endif
    for( ; x + 8 <= width; x += 8 )
    {
      const __m128i vMerge = _mm_loadu_si128( (const __m128i*) &dst[x] );
      const __m128i vIntra = _mm_loadu_si128( (const __m128i*) &intraPred[x] );
      const __m128i vLo    = ciipBlend4( _mm_unpacklo_epi16( vMerge, vIntra ), vWeights );
      const __m128i vHi    = ciipBlend4( _mm_unpackhi_epi16( vMerge, vIntra ), vWeights );
      _mm_storeu_si128( (__m128i*) &dst[x], _mm_packs_epi32( vLo, vHi ) );
    }
    if( x < width )
    {
      const __m128i vMerge = _mm_loadl_epi64( (const __m128i*) &dst[x] );
      const __m128i vIntra = _mm_loadl_epi64( (const __m128i*) &intraPred[x] );
      const __m128i vOut   = ciipBlend4( _mm_unpacklo_epi16( vMerge, vIntra ), vWeights );
      _mm_storel_epi64( (__m128i*) &dst[x], _mm_packs_epi32( vOut, vOut ) );
    }
  }
}

template<X86_VEXT vext>
void IntraPrediction::_initIntraPredictionX86()
{
  IntraPredAngleCore4 = IntraPredAngleCore_SIMD<vext, 4>;
  IntraPredAngleCore8 = IntraPredAngleCore_SIMD<vext, 8>;
  IntraPredAngleChroma4 = IntraPredAngleChroma_SIMD<vext, 4>;
  IntraPredAngleChroma8 = IntraPredAngleChroma_SIMD<vext, 8>;
  IntraPredAngPdpc = IntraPredAngPdpc_SIMD<vext>;

  IntraPredSampleFilter8 = IntraPredSampleFilter_SIMD<vext, 8>;
  IntraPredSampleFilter16 = IntraPredSampleFilter_SIMD<vext, 16>;

  MipMatrixMul = MipMatrixMul_SIMD<vext>;
  m_matrixIntraPred.m_predictorMip.MatrixMul = MipMatrixMul;
  MipUpsampleHor = MipUpsampleHor_SIMD<vext>;
  m_matrixIntraPred.m_predictorMip.UpsampleHor = MipUpsampleHor;

  xPredIntraPlanar = xPredIntraPlanar_SIMD<vext>;
  CiipBlend = CiipBlend_SIMD<vext>;
  IntraPredHorVerPdpc = IntraPredHorVerPdpc_SIMD<vext>;

  GetLumaRecPixel420           = GetLumaRecPixel420SIMD<vext>;
  GetLumaRecPixel420Collocated = GetLumaRecPixel420CollocatedSIMD<vext>;
  GetLumaRecPixel420Left       = GetLumaRecPixel420Left_SIMD<vext>;

}
template void IntraPrediction::_initIntraPredictionX86<SIMDX86>();

#endif // TARGET_SIMD_X86
#endif

}
