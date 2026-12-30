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

#include <iostream>
#include <iomanip>
#include <functional>
#include <limits.h>
#include <cmath>

#include "CommonLib/AdaptiveLoopFilter.h"
#include "CommonLib/CommonDef.h"
#include "CommonLib/InterPrediction.h"
#include "CommonLib/InterpolationFilter.h"
#include "CommonLib/IntraPrediction.h"
#include "CommonLib/LoopFilter.h"
#include "CommonLib/Picture.h"
#include "CommonLib/SampleAdaptiveOffset.h"
#include "CommonLib/TrQuant.h"
#include "CommonLib/TrQuant_EMT.h"
#include "CommonLib/Quant.h"
#include "FilmGrain/FilmGrain.h"
#include "FilmGrain/FilmGrainImplARM.h"
#include "FilmGrain/FilmGrainImplX86.h"
#include "vvdec/vvdecimpl.h"

using namespace vvdec;

#define NUM_CASES 100

template<typename T>
static inline bool compare_value( const std::string& context, const T ref, const T opt )
{
  if( opt != ref )
  {
    std::cerr << "failed: " << context << "\n"
              << "  mismatch:  ref=" << +ref << "  opt=" << +opt << "\n";
  }
  return opt == ref;
}

template<typename T>
static inline bool compare_values_1d( const std::string& context, const T* ref, const T* opt, unsigned length )
{
  for( unsigned idx = 0; idx < length; ++idx )
  {
    if( ref[idx] != opt[idx] )
    {
      std::cout << "failed: " << context << "\n"
                << "  mismatch:  ref[" << idx << "]=" << +ref[idx] << "  opt[" << idx << "]=" << +opt[idx] << "\n";
      return false;
    }
  }
  return true;
}

template<typename T, typename U = T>
static inline bool compare_values_2d( const std::string& context, const T* ref, const T* opt, unsigned rows,
                                      unsigned cols, unsigned stride = 0, U tolerance = U( 0 ) )
{
  stride = stride != 0 ? stride : cols;

  auto abs_diff = []( T value1, T value2 ) -> U { return static_cast<U>( std::abs( value1 - value2 ) ); };

  for( unsigned row = 0; row < rows; ++row )
  {
    for( unsigned col = 0; col < cols; ++col )
    {
      unsigned idx = row * stride + col;
      if( abs_diff( ref[idx], opt[idx] ) > tolerance )
      {
        std::cout << "failed: " << context << "\n"
                  << "  mismatch:  ref[" << row << "*" << stride << "+" << col << "]=" << +ref[idx] << "  opt[" << row
                  << "*" << stride << "+" << col << "]=" << +opt[idx] << "\n";
        return false;
      }
    }
  }
  return true;
}

template<typename T>
class MinMaxGenerator
{
public:
  explicit MinMaxGenerator( unsigned bits, bool is_signed = true )
  {
    if( is_signed )
    {
      T half = 1 << ( bits - 1 );
      m_min = -half;
      m_max = half - 1;
    }
    else
    {
      m_min = 0;
      m_max = ( 1 << bits ) - 1;
    }
  }

  T operator()() const
  {
    return ( rand() & 1 ) ? m_max : m_min;
  }

  std::string input_type() const
  {
    return "MinOrMax";
  }

private:
  T m_min;
  T m_max;
};

template<typename T>
class InputGenerator
{
public:
  explicit InputGenerator( unsigned bits, bool is_signed = true ) : m_bits( bits ), m_signed( is_signed )
  {
  }

  T operator()() const
  {
    if( !m_signed )
    {
      return static_cast<T>( rand() & ( ( 1 << m_bits ) - 1 ) );
    }
    else
    {
      return ( rand() & ( ( 1 << m_bits ) - 1 ) ) - ( 1 << m_bits >> 1 );
    }
  }

  std::string input_type() const
  {
    return "Rand";
  }

private:
  unsigned m_bits;
  bool m_signed;
};

template<typename T>
class TrafoGenerator
{
public:
  explicit TrafoGenerator( unsigned bits ) : m_bits( bits )
  {
  }

  T operator()() const
  {
    return ( rand() & ( ( 1 << m_bits ) - 1 ) ) - ( 1 << m_bits >> 1 );
  }

private:
  unsigned m_bits;
};

class DimensionGenerator
{
public:
  unsigned get( unsigned min, unsigned max, unsigned mod = 1 ) const
  {
    CHECK( max < min, "max should be >= min" );
    CHECK( mod == 0, "mod must be >= 1" );                   // Avoids div by 0.
    CHECK( min == 0 && max == UINT_MAX, "range too large" ); // Avoids (max-min+1)==0.
    unsigned ret = rand() % ( max - min + 1 ) + min;
    ret -= ret % mod;
    return ret;
  }

  bool getBool() const
  {
    return get( 0, 1 ) != 0;
  }

  template<typename T>
  T getOneOf( const std::vector<T>& values ) const
  {
    CHECK( values.empty(), "getOneOf: values vector must not be empty" );
    return values[rand() % values.size()];
  }
};

#if ENABLE_SIMD_TCOEFF_OPS
template<typename G, typename T>
static bool check_one_fastInvCore( TCoeffOps* ref, TCoeffOps* opt, unsigned idx, unsigned trSize, unsigned lines,
                                   unsigned reducedLines, unsigned rows, G input_generator, T trafo_generator )
{
  CHECK( lines == 0, "Lines must be non-zero." );
  CHECK( reducedLines > lines, "ReducedLines must be less than or equal to lines." );
  CHECK( rows == 0, "Rows must be non-zero." );
  CHECK( rows > trSize, "Rows must not be larger than transformation size." );

  std::ostringstream sstm;
  sstm << "fastInvCore trSize=" << trSize << " lines=" << lines << " reducedLines=" << reducedLines << " rows=" << rows;

  TMatrixCoeff* it = ( TMatrixCoeff* )xMalloc( TMatrixCoeff, trSize * trSize );
  TCoeff* src = ( TCoeff* )xMalloc( TCoeff, trSize * lines );
  TCoeff* dst_ref = ( TCoeff* )xMalloc( TCoeff, trSize * lines );
  TCoeff* dst_opt = ( TCoeff* )xMalloc( TCoeff, trSize * lines );

  // First `rows` of coefficients are non-zero, remainder are zero.
  std::generate_n( it, rows * trSize, trafo_generator );
  std::fill_n( it + rows * trSize, (trSize - rows) * trSize, 0 );

  std::generate_n( src, trSize * lines, input_generator );
  memset( dst_ref, 0, trSize * lines * sizeof( TCoeff ) );
  memset( dst_opt, 0, trSize * lines * sizeof( TCoeff ) );

  ref->fastInvCore[idx]( it, src, dst_ref, lines, reducedLines, rows );
  opt->fastInvCore[idx]( it, src, dst_opt, lines, reducedLines, rows );

  const bool passed = compare_values_2d( sstm.str(), dst_ref, dst_opt, trSize, lines );

  xFree( it );
  xFree( src );
  xFree( dst_ref );
  xFree( dst_opt );

  return passed;
}

static bool check_fastInvCore( TCoeffOps* ref, TCoeffOps* opt, unsigned num_cases, unsigned idx, unsigned trSize )
{
  printf( "Testing TCoeffOps::fastInvCore trSize=%d\n", trSize );

  InputGenerator<TCoeff> g{ 16 };
  TrafoGenerator<TMatrixCoeff> t{ 8 };
  DimensionGenerator rng;

  for( unsigned i = 0; i < num_cases; ++i )
  {
    unsigned lines = 1 << rng.get( 1, 6 );
    unsigned reducedLines = lines == 2 ? lines : std::min( 32u, rng.get( 4, lines, 4 ) );
    // In real decoding rows may be either a multiple of four, or exactly one.
    unsigned rows = std::max(1u, rng.get( 0, trSize, 4 ));
    if( !check_one_fastInvCore( ref, opt, idx, trSize, lines, reducedLines, rows, g, t ) )
    {
      return false;
    }
  }

  return true;
}

static bool test_TCoeffOps()
{
  TCoeffOps ref;
  TCoeffOps opt;

#if defined( TARGET_SIMD_X86 )
  opt.initTCoeffOpsX86();
#endif
#if defined( TARGET_SIMD_ARM )
  opt.initTCoeffOpsARM();
#endif

  unsigned num_cases = NUM_CASES;
  bool passed = true;

  passed = check_fastInvCore( &ref, &opt, num_cases, 0, 4 ) && passed;
  passed = check_fastInvCore( &ref, &opt, num_cases, 1, 8 ) && passed;
  passed = check_fastInvCore( &ref, &opt, num_cases, 2, 16 ) && passed;
  passed = check_fastInvCore( &ref, &opt, num_cases, 3, 32 ) && passed;
  passed = check_fastInvCore( &ref, &opt, num_cases, 4, 64 ) && passed;

  return passed;
}

static bool check_one_invLfnst( TrQuant* ref, TrQuant* opt, uint32_t mode, uint32_t index, uint32_t size,
                                int zeroOutSize, const std::string& variant, const std::function<int()>& gen )
{
  const int trSize = ( size > 4 ) ? 48 : 16;

  int src[16];
  int dst_ref[48];
  int dst_opt[48];

  std::generate_n( src, 16, gen );
  if( zeroOutSize == 8 )
  {
    // poison the inactive tail: a kernel that reads past zeroOutSize would pick
    // these up and produce a mismatch against the reference.
    for( int i = 8; i < 16; i++ )
    {
      src[i] = ( i % 2 == 0 ) ? 32767 : -32768;
    }
  }

  memset( dst_ref, 0, sizeof( dst_ref ) );
  memset( dst_opt, 0, sizeof( dst_opt ) );

  ref->invLfnstNxN( src, dst_ref, mode, index, size, zeroOutSize );
  opt->invLfnstNxN( src, dst_opt, mode, index, size, zeroOutSize );

  std::ostringstream sstm;
  sstm << "invLfnstNxN size=" << size << " mode=" << mode << " index=" << index << " zeroOutSize=" << zeroOutSize
       << " input=" << variant;
  return compare_values_1d( sstm.str(), dst_ref, dst_opt, ( unsigned )trSize );
}

static bool test_InvLfnst()
{
  InterPrediction ipRef;
  InterPrediction ipOpt;
  TrQuant         ref{ &ipRef, nullptr, /*enableOpt=*/false };
  TrQuant         opt{ &ipOpt, &ref,    /*enableOpt=*/true };

  InputGenerator<int> randGen{ 16 };
  MinMaxGenerator<int> extremeGen{ 16 };

  bool passed = true;

  for( uint32_t size : { 4u, 8u } )
  {
    for( uint32_t mode = 0; mode < 4; mode++ )
    {
      for( uint32_t index = 0; index < 2; index++ )
      {
        for( int zeroOutSize : { 8, 16 } )
        {
          // directed cases first, then the random sweep.
          passed = check_one_invLfnst( &ref, &opt, mode, index, size, zeroOutSize, "zero",
                                       [] { return 0; } ) && passed;
          passed = check_one_invLfnst( &ref, &opt, mode, index, size, zeroOutSize, "minmax",
                                       [&] { return extremeGen(); } ) && passed;

          for( int i = 0; i < NUM_CASES; i++ )
          {
            passed = check_one_invLfnst( &ref, &opt, mode, index, size, zeroOutSize, "rand",
                                         [&] { return randGen(); } ) && passed;
          }
        }
      }
    }
  }

  return passed;
}
#endif // ENABLE_SIMD_TCOEFF_OPS

#if ENABLE_SIMD_OPT_PICTURE
static bool check_one_paddPicBorder( const std::string& name, Picture* ref, Picture* opt, int width, int height,
                                     int xmargin, int ymargin )
{
  InputGenerator<Pel> g{ 10, /*is_signed=*/false };
  DimensionGenerator rng;

  const unsigned w = width + 2 * xmargin;
  const unsigned stride = rng.get( w, w + MAX_CU_SIZE );
  const unsigned buf_size = stride * ( height + 2 * ymargin );

  std::vector<Pel> refBuf( buf_size );
  std::generate( refBuf.begin(), refBuf.end(), g );

  std::vector<Pel> optBuf = refBuf;

  Pel* refPi = refBuf.data() + ymargin * stride + xmargin;
  Pel* optPi = optBuf.data() + ymargin * stride + xmargin;

  if( name == "Bottom" )
  {
    ref->paddPicBorderBot( refPi, stride, width, xmargin, ymargin );
    opt->paddPicBorderBot( optPi, stride, width, xmargin, ymargin );
  }
  else if( name == "Top" )
  {
    ref->paddPicBorderTop( refPi, stride, width, xmargin, ymargin );
    opt->paddPicBorderTop( optPi, stride, width, xmargin, ymargin );
  }
  else
  {
    ref->paddPicBorderLeftRight( refPi, stride, width, xmargin, height );
    opt->paddPicBorderLeftRight( optPi, stride, width, xmargin, height );
  }

  std::ostringstream sstm;
  sstm << "paddPicBorder" << name << " width=" << width << " height=" << height << " xmargin=" << xmargin
       << " ymargin=" << ymargin << " stride=" << stride;

  return compare_values_1d( sstm.str(), refBuf.data(), optBuf.data(), buf_size );
}

static bool check_paddPicBorder( const std::string& name, Picture* ref, Picture* opt )
{
  printf( "Testing Picture::paddPicBorder%s\n", name.c_str() );

  // Mirrors getComponentScaleX()/getComponentScaleY() for the tested formats.
  static constexpr int scales[][2] = {
      { 0, 0 }, // 444 chroma / luma.
      { 1, 1 }, // 420 chroma.
      { 1, 0 }, // 422 chroma.
  };

  bool passed = true;
  // Cover component widths observed in real decoding cases.
  for( int width : { 208, 384, 416, 640, 768, 832, 840, 1280, 1680, 3840 } )
  {
    for( int maxCUWidth : { 32, 64, 128 } )
    {
      const int margin = 16 + maxCUWidth;
      for( const auto& scale : scales )
      {
        const int xmargin = margin >> scale[0];
        const int ymargin = margin >> scale[1];

        if( name == "LeftRight" )
        {
          // extendPicBorderBuf passes 1 + p.height / 2 to paddPicBorderLeftRight. These values
          // cover heights observed in real decoding cases.
          for( int height : { 3, 33, 61, 65, 97, 121, 181, 193, 209, 241, 361, 417, 1081 } )
          {
            passed = check_one_paddPicBorder( name, ref, opt, width, height, xmargin, ymargin ) && passed;
          }
        }
        else
        {
          passed = check_one_paddPicBorder( name, ref, opt, width, 1, xmargin, ymargin ) && passed;
        }
      }
    }
  }

  return passed;
}

static bool test_Picture()
{
  Picture ref( /*enableOpt=*/false );
  Picture opt( /*enableOpt=*/true );

  bool passed = true;
  passed = check_paddPicBorder( "Bottom", &ref, &opt ) && passed;
  passed = check_paddPicBorder( "Top", &ref, &opt ) && passed;
  passed = check_paddPicBorder( "LeftRight", &ref, &opt ) && passed;

  return passed;
}
#endif // ENABLE_SIMD_OPT_PICTURE

#if ENABLE_SIMD_OPT_ALF
template<typename G>
static bool check_one_deriveClassificationBlk( AdaptiveLoopFilter* ref, AdaptiveLoopFilter* opt, ptrdiff_t srcStride,
                                               unsigned int w, unsigned int h, int x, int y, G input_generator )
{
  CHECK( srcStride < w, "OrgStride must be greater than or equal to width" );

  std::ostringstream sstm;
  sstm << "deriveClassificationBlk srcStride=" << srcStride << " w=" << w << " h=" << h;

  DimensionGenerator rng;

  const Area blk{ x, y, w, h };

  // Padding to src memory so that deriveClassificationBlk can safely index [-3,+3] rows.
  constexpr int pad = 3;

  std::vector<Pel> src( ( y + h + 2 * pad ) * srcStride );
  std::generate( src.begin(), src.end(), input_generator );

  Size sz{ w, h };
  CPelBuf areaBufSrc{ src.data() + pad * srcStride + pad, srcStride, sz };

  std::array<AlfClassifier, AdaptiveLoopFilter::m_CLASSIFICATION_ARR_SIZE> classifier_ref;
  std::array<AlfClassifier, AdaptiveLoopFilter::m_CLASSIFICATION_ARR_SIZE> classifier_opt;

  const int vbCTUHeight = rng.getOneOf<int>( { 32, 64, 128 } );
  const int vbPos = vbCTUHeight - ALF_VB_POS_ABOVE_CTUROW_LUMA;

  const int shift = rng.getOneOf<int>( { 8, 10 } ) + 4;
  ref->m_deriveClassificationBlk( classifier_ref.data(), areaBufSrc, blk, shift, vbCTUHeight, vbPos );
  opt->m_deriveClassificationBlk( classifier_opt.data(), areaBufSrc, blk, shift, vbCTUHeight, vbPos );

  bool passed = true;
  // Optimized version writes extra data in the struct, so compare only the used part.
  for( int i = 0; i < blk.height / 4; ++i )
  {
    for( int j = 0; j < blk.width / 4; ++j )
    {
      int index = i * ( AdaptiveLoopFilter::m_CLASSIFICATION_BLK_SIZE / 4 ) + j;
      const AlfClassifier& refCl = classifier_ref[index];
      const AlfClassifier& optCl = classifier_opt[index];

      passed = compare_value( sstm.str(), refCl.classIdx, optCl.classIdx ) && passed;
      passed = compare_value( sstm.str(), refCl.transposeIdx, optCl.transposeIdx ) && passed;
    }
  }

  return passed;
}

template<AlfFilterType filtType, typename G>
static bool check_one_filterBlk( AdaptiveLoopFilter* ref, AdaptiveLoopFilter* opt, ptrdiff_t srcStride,
                                 ptrdiff_t dstStride, unsigned int w, unsigned int h, int bitDepth, G input_generator )
{
  CHECK( srcStride < w, "OrgStride must be greater than or equal to width" );
  CHECK( dstStride < w, "BufStride must be greater than or equal to width" );

  std::ostringstream sstm;
  sstm << "filterBlk srcStride=" << srcStride << " dstStride=" << dstStride << " w=" << w << " h=" << h
       << " bd=" << bitDepth;

  ClpRng clpRng{ bitDepth };

  // Padding to src memory so that filterBlk can safely index [-3,+3] rows.
  constexpr int pad = 3;
  std::vector<Pel> src( ( h + 2 * pad ) * srcStride );
  std::vector<Pel> dst_ref( h * dstStride );
  std::vector<Pel> dst_opt( h * dstStride );
  std::generate( src.begin(), src.end(), input_generator );

  const Area blk{ 0, 0, w, h };

  Size sz{ w, h };
  AreaBuf<Pel> areaBufDst_ref{ dst_ref.data(), dstStride, sz };
  AreaBuf<Pel> areaBufDst_opt{ dst_opt.data(), dstStride, sz };
  AreaBuf<const Pel> areaBufSrc{ src.data() + pad * srcStride, srcStride, sz };

  DimensionGenerator rng;

  if( filtType == ALF_FILTER_7 )
  {
    ComponentID compId = COMPONENT_Y;
    ChromaFormat chromaFormat = CHROMA_400;

    // Give all three planes same buffer, as only one of them is active in filterBlk.
    PelUnitBuf dstUnitBuf_ref{
        chromaFormat,
        areaBufDst_ref, // COMPONENT_Y
        areaBufDst_ref, // COMPONENT_Cb
        areaBufDst_ref  // COMPONENT_Cr
    };
    PelUnitBuf dstUnitBuf_opt{ chromaFormat, areaBufDst_opt, areaBufDst_opt, areaBufDst_opt };
    CPelUnitBuf srcUnitBuf{ chromaFormat, areaBufSrc, areaBufSrc, areaBufSrc };

    const size_t numBlocks = AdaptiveLoopFilter::m_CLASSIFICATION_ARR_SIZE * ( ( h + 3 ) / 4 );
    std::vector<AlfClassifier> classifier;
    for( unsigned i = 0; i < numBlocks; ++i )
    {
      const uint8_t classIdx = rng.get( 0, MAX_NUM_ALF_CLASSES - 1 );
      const uint8_t transposeIdx = rng.get( 0, MAX_NUM_ALF_TRANSPOSE_ID - 1 );
      classifier.emplace_back( classIdx, transposeIdx );
    }

    const int vbCTUHeight = rng.getOneOf<int>( { 32, 64, 128 } );
    const int vbPos = vbCTUHeight - ALF_VB_POS_ABOVE_CTUROW_LUMA;

    // Build full coefficient and clip arrays for all classes and transpose variants.
    constexpr size_t LumaSz = MAX_NUM_ALF_TRANSPOSE_ID * MAX_NUM_ALF_CLASSES * MAX_NUM_ALF_LUMA_COEFF;
    std::vector<short> coeffLuma( LumaSz );
    std::vector<short> clipLuma( LumaSz );

    for( unsigned t = 0; t < MAX_NUM_ALF_TRANSPOSE_ID; ++t )
    {
      for( unsigned c = 0; c < MAX_NUM_ALF_CLASSES; ++c )
      {
        int offset = ( t * MAX_NUM_ALF_CLASSES + c ) * MAX_NUM_ALF_LUMA_COEFF;
        auto coeff_idx = rng.get( 0, ALF_FIXED_FILTER_NUM - 1 );
        for( unsigned i = 0; i < MAX_NUM_ALF_LUMA_COEFF; ++i )
        {
          coeffLuma[offset + i] = static_cast<short>( AdaptiveLoopFilter::m_fixedFilterSetCoeff[coeff_idx][i] );
          auto clip_idx = rng.get( 0, AdaptiveLoopFilter::MaxAlfNumClippingValues - 1 );
          clipLuma[offset + i] = AdaptiveLoopFilter::m_alfClippVls[bitDepth - 8][clip_idx];
        }
      }
    }

    auto check7x7 = [&]( bool isFixedFilterSet, const char* mode )
    {
      std::fill( dst_ref.begin(), dst_ref.end(), 0 );
      std::fill( dst_opt.begin(), dst_opt.end(), 0 );

      ref->m_filter7x7Blk( classifier.data(), dstUnitBuf_ref, srcUnitBuf, blk, compId, coeffLuma.data(),
                           clipLuma.data(), clpRng, vbCTUHeight, vbPos, isFixedFilterSet );
      opt->m_filter7x7Blk( classifier.data(), dstUnitBuf_opt, srcUnitBuf, blk, compId, coeffLuma.data(),
                           clipLuma.data(), clpRng, vbCTUHeight, vbPos, isFixedFilterSet );

      return compare_values_2d( sstm.str() + mode, dst_ref.data(), dst_opt.data(), h, w, ( unsigned )dstStride );
    };

    bool passed = check7x7( false, " isFixedFilterSet=false" );
    std::fill( clipLuma.begin(), clipLuma.end(), AdaptiveLoopFilter::m_alfClippVls[bitDepth - 8][0] );
    passed = check7x7( true, " isFixedFilterSet=true" ) && passed;

    return passed;
  }
  else
  {
    ComponentID compId = COMPONENT_Cb;
    ChromaFormat chromaFormat = CHROMA_444;

    // Give all three planes same buffer, as only one of them is active in filterBlk.
    PelUnitBuf dstUnitBuf_ref{
        chromaFormat,
        areaBufDst_ref, // COMPONENT_Y
        areaBufDst_ref, // COMPONENT_Cb
        areaBufDst_ref  // COMPONENT_Cr
    };
    PelUnitBuf dstUnitBuf_opt{ chromaFormat, areaBufDst_opt, areaBufDst_opt, areaBufDst_opt };
    CPelUnitBuf srcUnitBuf{ chromaFormat, areaBufSrc, areaBufSrc, areaBufSrc };

    constexpr size_t numSampleChromaCoeff = 25;
    // Values taken from real codec runs.
    short chromaCoeffs[numSampleChromaCoeff][MAX_NUM_ALF_CHROMA_COEFF + 1] = {
        { -11, 2, 20, 3, -9, 23 },   { -10, 11, 14, 15, 10, 18 }, { -5, 0, 11, 5, -2, -4 },
        { -3, 8, 9, 9, 0, -23 },     { -10, 2, 13, 0, 13, 24 },   { -8, -2, 10, 4, -8, 18 },
        { 2, 2, -14, 3, 5, -14 },    { 2, 2, -7, 2, 3, -5 },      { 3, 2, -11, 5, 6, -14 },
        { -3, 1, 12, -2, 5, -4 },    { -2, -6, 33, -9, -8, 30 },  { -1, -5, 10, -5, 16, 8 },
        { -5, 11, 7, 6, -9, 20 },    { -11, 3, 12, 7, -8, 15 },   { -7, 2, 23, -3, -4, 37 },
        { -5, 6, 11, 14, -13, 17 },  { -8, 28, 21, 30, -10, 19 }, { -11, 2, 20, 3, -9, 23 },
        { -10, 11, 14, 15, 10, 18 }, { -6, 6, 16, 8, 15, 14 },    { -5, 13, 8, 11, -5, 7 },
        { -8, 34, 13, 11, -7, 11 },  { 15, -4, 4, -4, 10, -3 },   { -5, 16, 10, -2, -5, 8 },
        { 3, -5, -3, -3, 3, -1 } };

    short* chromaCoeff = chromaCoeffs[rng.get( 0, numSampleChromaCoeff - 1 )];

    std::vector<short> chrmClip( MAX_NUM_ALF_CHROMA_COEFF + 1, 0 );
    for( unsigned i = 0; i < MAX_NUM_ALF_CHROMA_COEFF; ++i )
    {
      auto clip_idx = rng.get( 0, AdaptiveLoopFilter::MaxAlfNumClippingValues - 1 );
      chrmClip[i] = AdaptiveLoopFilter::m_alfClippVls[bitDepth - 8][clip_idx];
    }

    const int vbCTUHeight = rng.getOneOf<int>( { 16, 32 } );
    const int vbPos = vbCTUHeight - ALF_VB_POS_ABOVE_CTUROW_CHMA;

    // The classifier is unused for 5x5 chroma filtering, so pass nullptr.
    ref->m_filter5x5Blk( nullptr, dstUnitBuf_ref, srcUnitBuf, blk, compId, chromaCoeff, chrmClip.data(), clpRng,
                         vbCTUHeight, vbPos, /*isFixedFilterSet = */ false );
    opt->m_filter5x5Blk( nullptr, dstUnitBuf_opt, srcUnitBuf, blk, compId, chromaCoeff, chrmClip.data(), clpRng,
                         vbCTUHeight, vbPos, /*isFixedFilterSet = */ false );
    return compare_values_2d( sstm.str(), dst_ref.data(), dst_opt.data(), h, w, ( unsigned )dstStride );
  }
}

static bool check_deriveClassificationBlk( AdaptiveLoopFilter* ref, AdaptiveLoopFilter* opt, unsigned num_cases, int w,
                                           int h )
{
  printf( "Testing AdaptiveLoopFilter::check_deriveClassificationBlk w=%d h=%d\n", w, h );

  DimensionGenerator rng;
  InputGenerator<TCoeff> g{ 10, /*is_signed=*/false };
  for( unsigned i = 0; i < num_cases; ++i )
  {
    unsigned x = rng.get( 0, MAX_CU_SIZE, 8 );
    unsigned y = rng.get( 0, MAX_CU_SIZE, 8 );

    constexpr int padL = 3;
    constexpr int padR = 15; // Allow extra right-side samples for 8-lane SIMD loads.

    // Ensure each row is wide enough for the block position (x), block width (w), and left/right padding.
    unsigned srcStride = std::max<unsigned>( rng.get( w, MAX_CU_SIZE ), x + w + padL + padR );

    if( !check_one_deriveClassificationBlk( ref, opt, srcStride, w, h, x, y, g ) )
    {
      return false;
    }
  }

  return true;
}

template<AlfFilterType filtType>
static bool check_filterBlk( AdaptiveLoopFilter* ref, AdaptiveLoopFilter* opt, unsigned num_cases, int w, int h )
{
  printf( "Testing AdaptiveLoopFilter::filterBlk filterType=%s w=%d h=%d\n",
          filtType == ALF_FILTER_7 ? "ALF_FILTER_7" : "ALF_FILTER_5", w, h );

  DimensionGenerator rng;

  for( unsigned int bitDepth : { 8, 10 } )
  {
    InputGenerator<TCoeff> g{ bitDepth, /*is_signed=*/false };
    for( unsigned i = 0; i < num_cases; ++i )
    {
      unsigned srcStride = rng.get( w + 4, MAX_CU_SIZE );  // +4 to prevent overreads in x86 simd implemenation
      unsigned dstStride = rng.get( w, MAX_CU_SIZE );

      if( !check_one_filterBlk<filtType>( ref, opt, srcStride, dstStride, w, h, bitDepth, g ) )
      {
        return false;
      }
    }
  }
  return true;
}

static int16_t getRandomCcAlfCoeff( DimensionGenerator& rng )
{
  // CC-ALF coeffs are signalled as zero or signed powers of two from mapped 3-bit abs levels.
  static constexpr int16_t ccAlfCoeffLevels[] = { 0, 1, -1, 2, -2, 4, -4, 8, -8, 16, -16, 32, -32, 64, -64 };
  return ccAlfCoeffLevels[rng.get( 0, sizeof( ccAlfCoeffLevels ) / sizeof( ccAlfCoeffLevels[0] ) - 1 )];
}

static bool check_one_filterBlkCcAlf( AdaptiveLoopFilter* ref, AdaptiveLoopFilter* opt, ChromaFormat chromaFormat,
                                      unsigned chromaW, unsigned chromaH, std::ostringstream& sstm_test )
{
  CHECK( chromaW % 4, "filterBlkCcAlf width must be a multiple of 4" );
  CHECK( chromaH % 4, "filterBlkCcAlf height must be a multiple of 4" );

  static constexpr unsigned bd = 10; // Test 10-bit only as bit depth only changes the ClipPel range and offset.
  const ClpRngs clpRng{ ( int )bd };
  DimensionGenerator rng;
  InputGenerator<Pel> gen{ bd, /*is_signed=*/false };

  static constexpr ComponentID compId = COMPONENT_Cb; // Cb is identical to Cr filtering, so test only one.

  // Randomize block offsets to exercise pointer offsetting and VB row calculation.
  const unsigned chromaX = rng.get( 0, MAX_CU_SIZE, 4 );
  const unsigned chromaY = rng.get( 0, MAX_CU_SIZE, 4 );

  const int scaleX = getComponentScaleX( compId, chromaFormat );
  const int scaleY = getComponentScaleY( compId, chromaFormat );
  const unsigned lumaW = chromaW << scaleX;
  const unsigned lumaH = chromaH << scaleY;

  // Luma source block offset (blkSrc), derived from the chroma block offset (blkDst).
  const unsigned lumaX = chromaX << scaleX;
  const unsigned lumaY = chromaY << scaleY;

  // Add luma padding so the seven CC-ALF neighbor samples stay in bounds.
  // The filter reads one sample left/right, one row above, and two rows below.
  static constexpr unsigned padL = 1;
  static constexpr unsigned padR = 16; // Allow extra right-side samples for SIMD vector loads.
  static constexpr unsigned padT = 1;
  static constexpr unsigned padB = 2;
  static constexpr unsigned lumaPadX = padL + padR;
  static constexpr unsigned lumaPadY = padT + padB;

  const unsigned lumaRows = lumaH + lumaY;
  const unsigned lumaCols = lumaW + lumaX;
  const unsigned lumaPaddedRows = lumaRows + lumaPadY;
  const unsigned lumaPaddedCols = lumaCols + lumaPadX;
  const unsigned lumaMaxPaddedCols = MAX_CU_SIZE + lumaX + lumaPadX;

  const unsigned chromaRows = chromaH + chromaY;
  const unsigned chromaCols = chromaW + chromaX;
  const unsigned chromaMaxCols = MAX_CU_SIZE + chromaX;

  // Strides must also cover the block offset (and luma padding) so blkDst/blkSrc stay in bounds.
  const ptrdiff_t lumaStride = rng.get( lumaPaddedCols, lumaMaxPaddedCols );
  const ptrdiff_t chromaStride = rng.get( chromaCols, chromaMaxCols );

  std::ostringstream sstm_subtest;
  sstm_subtest << sstm_test.str() << " lumaStride=" << lumaStride << " chromaStride=" << chromaStride
               << " chromaW=" << chromaW << " chromaH=" << chromaH << " chromaX=" << chromaX << " chromaY=" << chromaY;

  std::vector<Pel> luma( lumaPaddedRows * lumaStride ); // Create luma buffer with padding.
  std::vector<Pel> chromaRef( chromaRows * chromaStride );

  std::generate( luma.begin(), luma.end(), gen );
  std::generate( chromaRef.begin(), chromaRef.end(), gen );

  std::vector<Pel> chromaOpt = chromaRef;

  // Buffer sizes describe the full plane (origin to the end of the filtered block).
  Size lumaSize{ lumaCols, lumaRows };
  Size chromaSize{ chromaCols, chromaRows };

  // filterBlkCcAlf only uses chromaFormat and srcY from srcUnitBuf.
  // The srcChroma plane is only used to form CPelUnitBuf.
  AreaBuf<const Pel> srcY{ luma.data() + padT * lumaStride + padL, lumaStride, lumaSize };
  AreaBuf<const Pel> srcChroma{ chromaRef.data(), chromaStride, chromaSize };
  CPelUnitBuf srcUnitBuf{ chromaFormat, srcY, srcChroma, srcChroma };

  PelBuf dstRef{ chromaRef.data(), chromaStride, chromaSize };
  PelBuf dstOpt{ chromaOpt.data(), chromaStride, chromaSize };

  int16_t coeff[MAX_NUM_CC_ALF_CHROMA_COEFF] = { 0 };
  for( unsigned i = 0; i < MAX_NUM_CC_ALF_CHROMA_COEFF - 1; ++i )
  {
    coeff[i] = getRandomCcAlfCoeff( rng );
  }

  const Area blkDst{ ( int )chromaX, ( int )chromaY, chromaW, chromaH };
  const Area blkSrc{ ( int )lumaX, ( int )lumaY, lumaW, lumaH };

  const int sps_log2_ctu_size_minus5 = rng.get( 0, 2 );          // From sps->setCTUSize().
  const int vbCTUHeight = 1 << ( sps_log2_ctu_size_minus5 + 5 ); // { 32, 64, 128 }
  const int vbPos = vbCTUHeight - ALF_VB_POS_ABOVE_CTUROW_LUMA;  // { 28, 60, 124 }

  ref->m_filterCcAlf( dstRef, srcUnitBuf, blkDst, blkSrc, compId, coeff, clpRng, vbCTUHeight, vbPos );
  opt->m_filterCcAlf( dstOpt, srcUnitBuf, blkDst, blkSrc, compId, coeff, clpRng, vbCTUHeight, vbPos );

  return compare_values_2d( sstm_subtest.str(), chromaRef.data(), chromaOpt.data(), chromaRows,
                            ( unsigned )chromaStride );
}

static constexpr const char* chromaFormatNames[NUM_CHROMA_FORMAT] =
{
  "CHROMA_400", "CHROMA_420", "CHROMA_422", "CHROMA_444"
};

static bool check_filterBlkCcAlf( AdaptiveLoopFilter* ref, AdaptiveLoopFilter* opt, unsigned num_cases,
                                  ChromaFormat chromaFormat, unsigned w, unsigned h )
{
  std::ostringstream sstm_test;
  sstm_test << "AdaptiveLoopFilter::filterBlkCcAlf format=" << chromaFormatNames[chromaFormat] << " w=" << w
            << " h=" << h;
  std::cout << "Testing " << sstm_test.str() << std::endl;

  bool passed = true;

  for( unsigned i = 0; i < num_cases; ++i )
  {
    passed = check_one_filterBlkCcAlf( ref, opt, chromaFormat, w, h, sstm_test ) && passed;
  }

  return passed;
}

static bool check_one_filterBlkCcAlfBoth( AdaptiveLoopFilter* ref, AdaptiveLoopFilter* opt, ChromaFormat chromaFormat,
                                          unsigned chromaW, unsigned chromaH, std::ostringstream& sstm_test )
{
  CHECK( chromaW % 4, "filterBlkCcAlfBoth width must be a multiple of 4" );
  CHECK( chromaH % 4, "filterBlkCcAlfBoth height must be a multiple of 4" );

  static constexpr unsigned bd = 10; // Test 10-bit only as bit depth only changes the ClipPel range and offset.
  const ClpRngs clpRng{ ( int )bd };
  DimensionGenerator rng;
  InputGenerator<Pel> gen{ bd, /*is_signed=*/false };

  // filterAreaChromaBothCc passes zero-origin areas, so clear all block offsets.
  static constexpr unsigned chromaX = 0;
  static constexpr unsigned chromaY = 0;
  static constexpr unsigned lumaX = 0;
  static constexpr unsigned lumaY = 0;

  const int scaleX = getComponentScaleX( COMPONENT_Cb, chromaFormat );
  const int scaleY = getComponentScaleY( COMPONENT_Cb, chromaFormat );
  const unsigned lumaW = chromaW << scaleX;
  const unsigned lumaH = chromaH << scaleY;

  // Add luma padding so the seven CC-ALF neighbor samples stay in bounds.
  // The filter reads one sample left/right, one row above, and two rows below.
  static constexpr unsigned padL = 1;
  static constexpr unsigned padR = 16; // Allow extra right-side samples for SIMD vector loads.
  static constexpr unsigned padT = 1;
  static constexpr unsigned padB = 2;
  static constexpr unsigned lumaPadX = padL + padR;
  static constexpr unsigned lumaPadY = padT + padB;

  const unsigned lumaRows = lumaH + lumaY;
  const unsigned lumaCols = lumaW + lumaX;
  const unsigned lumaPaddedRows = lumaRows + lumaPadY;
  const unsigned lumaPaddedCols = lumaCols + lumaPadX;
  const unsigned lumaMaxPaddedCols = MAX_CU_SIZE + lumaX + lumaPadX;

  const unsigned chromaRows = chromaH + chromaY;
  const unsigned chromaCols = chromaW + chromaX;
  const unsigned chromaMaxCols = MAX_CU_SIZE + chromaX;

  // Strides must also cover the block offset (and luma padding) so blkDst/blkSrc stay in bounds.
  const ptrdiff_t lumaStride = rng.get( lumaPaddedCols, lumaMaxPaddedCols );
  const ptrdiff_t chromaStride = rng.get( chromaCols, chromaMaxCols );

  std::ostringstream sstm_subtest;
  sstm_subtest << sstm_test.str() << " lumaStride=" << lumaStride << " chromaStride=" << chromaStride
               << " chromaW=" << chromaW << " chromaH=" << chromaH;

  std::vector<Pel> luma( lumaPaddedRows * lumaStride ); // Create luma buffer with padding.
  std::vector<Pel> cbRef( chromaRows * chromaStride );
  std::vector<Pel> crRef( chromaRows * chromaStride );

  std::generate( luma.begin(), luma.end(), gen );
  std::generate( cbRef.begin(), cbRef.end(), gen );
  std::generate( crRef.begin(), crRef.end(), gen );

  std::vector<Pel> cbOpt = cbRef;
  std::vector<Pel> crOpt = crRef;

  // Buffer sizes describe the full plane (origin to the end of the filtered block).
  Size lumaSize{ lumaCols, lumaRows };
  Size chromaSize{ chromaCols, chromaRows };

  // filterBlkCcAlfBoth only uses chromaFormat and srcY from srcUnitBuf.
  // srcCb/srcCr planes are only used to form CPelUnitBuf.
  AreaBuf<const Pel> srcY{ luma.data() + padT * lumaStride + padL, lumaStride, lumaSize };
  AreaBuf<const Pel> srcCb{ cbRef.data(), chromaStride, chromaSize };
  AreaBuf<const Pel> srcCr{ crRef.data(), chromaStride, chromaSize };
  CPelUnitBuf srcUnitBuf{ chromaFormat, srcY, srcCb, srcCr };

  PelBuf dstCbRef{ cbRef.data(), chromaStride, chromaSize };
  PelBuf dstCrRef{ crRef.data(), chromaStride, chromaSize };
  PelBuf dstCbOpt{ cbOpt.data(), chromaStride, chromaSize };
  PelBuf dstCrOpt{ crOpt.data(), chromaStride, chromaSize };

  int16_t coeffCb[MAX_NUM_CC_ALF_CHROMA_COEFF] = { 0 };
  int16_t coeffCr[MAX_NUM_CC_ALF_CHROMA_COEFF] = { 0 };
  for( unsigned i = 0; i < MAX_NUM_CC_ALF_CHROMA_COEFF - 1; ++i )
  {
    coeffCb[i] = getRandomCcAlfCoeff( rng );
    coeffCr[i] = getRandomCcAlfCoeff( rng );
  }

  const Area blkDst{ ( int )chromaX, ( int )chromaY, chromaW, chromaH };
  const Area blkSrc{ ( int )lumaX, ( int )lumaY, lumaW, lumaH };

  const int sps_log2_ctu_size_minus5 = rng.get( 0, 2 );          // From sps->setCTUSize().
  const int vbCTUHeight = 1 << ( sps_log2_ctu_size_minus5 + 5 ); // { 32, 64, 128 }
  const int vbPos = vbCTUHeight - ALF_VB_POS_ABOVE_CTUROW_LUMA;  // { 28, 60, 124 }

  ref->m_filterCcAlfBoth( dstCbRef, dstCrRef, srcUnitBuf, blkDst, blkSrc, coeffCb, coeffCr, clpRng, vbCTUHeight,
                          vbPos );
  opt->m_filterCcAlfBoth( dstCbOpt, dstCrOpt, srcUnitBuf, blkDst, blkSrc, coeffCb, coeffCr, clpRng, vbCTUHeight,
                          vbPos );

  bool passed = true;
  passed = compare_values_2d( sstm_subtest.str() + " Cb optimized", cbRef.data(), cbOpt.data(), chromaRows,
                              ( unsigned )chromaStride ) &&
           passed;
  passed = compare_values_2d( sstm_subtest.str() + " Cr optimized", crRef.data(), crOpt.data(), chromaRows,
                              ( unsigned )chromaStride ) &&
           passed;

  return passed;
}

static bool check_filterBlkCcAlfBoth( AdaptiveLoopFilter* ref, AdaptiveLoopFilter* opt, unsigned num_cases,
                                      ChromaFormat chromaFormat, unsigned w, unsigned h )
{
  std::ostringstream sstm_test;
  sstm_test << "AdaptiveLoopFilter::filterBlkCcAlfBoth format=" << chromaFormatNames[chromaFormat] << " w=" << w
            << " h=" << h;
  std::cout << "Testing " << sstm_test.str() << std::endl;

  bool passed = true;

  for( unsigned i = 0; i < num_cases; ++i )
  {
    passed = check_one_filterBlkCcAlfBoth( ref, opt, chromaFormat, w, h, sstm_test ) && passed;
  }

  return passed;
}

static bool test_AdaptiveLoopFilter()
{
  AdaptiveLoopFilter ref{ /*enableOpt=*/false };
  AdaptiveLoopFilter opt{ /*enableOpt=*/true };

  unsigned num_cases = NUM_CASES;
  bool passed = true;

  for( unsigned w : { 8, 16, 32 } )
  {
    for( unsigned h : { 4, 8, 16, 24, 32 } )
    {
      passed = check_deriveClassificationBlk( &ref, &opt, num_cases, w, h ) && passed;
    }
  }

  for( unsigned w : { 8, 16, 32 } )
  {
    for( unsigned h : { 4, 8, 16, 24, 32 } )
    {
      passed = check_filterBlk<ALF_FILTER_7>( &ref, &opt, num_cases, w, h ) && passed;
    }
  }

  for( unsigned w = 4; w <= 64; w += 4 )
  {
    for( unsigned h : { 4, 8, 16, 24, 32, 40, 48, 56, 64 } )
    {
      passed = check_filterBlk<ALF_FILTER_5>( &ref, &opt, num_cases, w, h ) && passed;
    }
  }

  // CHROMA_400 does not use the CC-ALF filter.
  for( ChromaFormat chromaFormat : { CHROMA_420, CHROMA_422, CHROMA_444 } )
  {
    for( unsigned w : { 4, 8, 12, 16, 20, 32, 64 } )
    {
      for( unsigned h : { 4, 8, 16, 24, 32 } )
      {
        passed = check_filterBlkCcAlf( &ref, &opt, num_cases, chromaFormat, w, h ) && passed;
        passed = check_filterBlkCcAlfBoth( &ref, &opt, num_cases, chromaFormat, w, h ) && passed;
      }
    }
  }

  return passed;
}
#endif // ENABLE_SIMD_OPT_ALF

#if ENABLE_SIMD_DBLF
template<typename G>
static bool check_one_xPelFilterLuma( LoopFilter* ref, LoopFilter* opt, ptrdiff_t stride, bool isVertical,
                                      bool isStrong, int bitDepth, int tc, bool bFilterSecondP, bool bFilterSecondQ,
                                      G input_generator, std::ostringstream& sstm_test )
{
  static constexpr unsigned buf_size = MAX_CU_SIZE * MAX_CU_SIZE;
  std::vector<Pel> src_ref( buf_size );
  std::generate( src_ref.begin(), src_ref.end(), input_generator );
  std::vector<Pel> src_opt = src_ref;

  const ClpRng clpRng{ bitDepth };

  // From xEdgeFilterLuma: weak-filter delta cutoff is derived as 10 * tc.
  const int iThrCut = tc * 10;

  // Adjust src pointers to allow indexing up to (-4 * offset) within xPelFilterLuma.
  Pel* ptr_ref = src_ref.data() + 4 * stride;
  Pel* ptr_opt = src_opt.data() + 4 * stride;

  const ptrdiff_t step   = isVertical ? stride : 1;
  const ptrdiff_t offset = isVertical ? 1 : stride;

  ref->xPelFilterLuma( ptr_ref, step, offset, tc, isStrong, iThrCut, bFilterSecondP, bFilterSecondQ, clpRng );
  opt->xPelFilterLuma( ptr_opt, step, offset, tc, isStrong, iThrCut, bFilterSecondP, bFilterSecondQ, clpRng );

  std::ostringstream sstm_subtest;
  sstm_subtest << sstm_test.str() << ( isVertical ? " step=" : " offset=" ) << stride << " tc=" << tc
               << " secondP=" << bFilterSecondP << " secondQ=" << bFilterSecondQ;
  return compare_values_1d( sstm_subtest.str(), src_ref.data(), src_opt.data(), buf_size );
}

static bool check_xPelFilterLuma( LoopFilter* ref, LoopFilter* opt, unsigned num_cases, bool isVertical, bool isStrong,
                                  int bitDepth )
{
  DimensionGenerator rng;
  InputGenerator<Pel> inp_gen{ ( unsigned )bitDepth, /*is_signed=*/false };
  bool passed = true;

  std::ostringstream sstm_test;
  sstm_test << "LoopFilter::pelFilterLuma" << ( isStrong ? "Strong" : "Weak" ) << ( isVertical ? "Ver" : "Hor" )
            << " bd=" << bitDepth;
  std::cout << "Testing " << sstm_test.str() << std::endl;

  for( unsigned n = 0; n < num_cases; n++ )
  {
    const ptrdiff_t stride = ( ptrdiff_t )rng.get( 8, MAX_CU_SIZE );

    // sm_tcTable[MAX_QP + DEFAULT_INTRA_TC_OFFSET] is 395; xEdgeFilterLuma scales it by bit depth.
    static constexpr int maxTc10Bit = 395;
    const int maxTc = bitDepth < 10 ? ( ( maxTc10Bit + ( 1 << ( 9 - bitDepth ) ) ) >> ( 10 - bitDepth ) )
                                    : ( maxTc10Bit << ( bitDepth - 10 ) );
    const int iTc = ( int )rng.get( 0, maxTc );

    const bool bFilterSecondP = rng.getBool();
    const bool bFilterSecondQ = rng.getBool();

    passed = check_one_xPelFilterLuma( ref, opt, stride, isVertical, isStrong, bitDepth, iTc, bFilterSecondP,
                                       bFilterSecondQ, inp_gen, sstm_test ) && passed;
  }

  return passed;
}

static bool check_xPelFilterChroma8( LoopFilter* ref, LoopFilter* opt, unsigned num_cases, bool isVertical,
                                     bool isChromaHorCTBBoundary, int bitDepth )
{
  DimensionGenerator rng;
  InputGenerator<Pel> inp_gen{ ( unsigned )bitDepth, /*is_signed=*/false };
  bool passed = true;

  std::ostringstream sstm_test;
  sstm_test << "LoopFilter::xPelFilterChroma8" << ( isVertical ? "Ver" : "Hor" ) << ( isChromaHorCTBBoundary ? "CTBBoundary" : "" )
            << " bd=" << bitDepth;
  std::cout << "Testing " << sstm_test.str() << std::endl;

  for( unsigned n = 0; n < num_cases; n++ )
  {
    const ptrdiff_t stride = ( ptrdiff_t )rng.get( 16, MAX_CU_SIZE );
    static constexpr unsigned buf_size = MAX_CU_SIZE * MAX_CU_SIZE;
    std::vector<Pel> src_ref( buf_size );
    std::generate( src_ref.begin(), src_ref.end(), inp_gen );
    std::vector<Pel> src_opt = src_ref;

    // per line: tc 0 (not filtered) or up to the largest tc of xGetChromaSegmentFilter(), weak or strong filter
    static constexpr int maxTc10Bit = 395;
    const int maxTc = bitDepth < 10 ? ( ( maxTc10Bit + ( 1 << ( 9 - bitDepth ) ) ) >> ( 10 - bitDepth ) )
                                    : ( maxTc10Bit << ( bitDepth - 10 ) );
    int16_t tc[8];
    bool    strong[8];
    const int mode = n % 4;   // all weak, all strong, mixed, mixed with lines that are not filtered
    for( int l = 0; l < 8; l++ )
    {
      tc    [l] = ( mode == 3 && rng.getBool() ) ? 0 : int16_t( rng.get( 1, maxTc ) );
      strong[l] = mode == 1 || ( mode >= 2 && rng.getBool() );
    }
    const ClpRng clpRng{ bitDepth };

    // the filter reads 4 samples on either side of the edge
    Pel* ptr_ref = src_ref.data() + 4 * stride + 4;
    Pel* ptr_opt = src_opt.data() + 4 * stride + 4;

    const ptrdiff_t step   = isVertical ? stride : 1;
    const ptrdiff_t offset = isVertical ? 1 : stride;

    ref->xPelFilterChroma8( ptr_ref, step, offset, tc, strong, isChromaHorCTBBoundary, clpRng );
    opt->xPelFilterChroma8( ptr_opt, step, offset, tc, strong, isChromaHorCTBBoundary, clpRng );

    std::ostringstream sstm_subtest;
    sstm_subtest << sstm_test.str() << " stride=" << stride << " mode=" << mode;
    passed = compare_values_1d( sstm_subtest.str(), src_ref.data(), src_opt.data(), buf_size ) && passed;
  }

  return passed;
}

static bool test_LoopFilter()
{
  LoopFilter ref{ /*enableOpt=*/false };
  LoopFilter opt{ /*enableOpt=*/true };

  unsigned num_cases = NUM_CASES;
  bool passed = true;

  for( int bitDepth : { 8, 10 } )
  {
    for( bool isVertical : { false, true } )
    {
      for( bool isStrong : { false, true } )
      {
        passed = check_xPelFilterLuma( &ref, &opt, num_cases, isVertical, isStrong, bitDepth ) && passed;
      }

      passed = check_xPelFilterChroma8( &ref, &opt, 4 * num_cases, isVertical, false, bitDepth ) && passed;
      if( !isVertical )
      {
        // the CTU boundary variant exists for horizontal edges only
        passed = check_xPelFilterChroma8( &ref, &opt, 4 * num_cases, isVertical, true, bitDepth ) && passed;
      }
    }
  }

  return passed;
}
#endif // ENABLE_SIMD_DBLF

#if ENABLE_SIMD_OPT_MCIF
template<int N, bool isVertical, bool isFirst, bool isLast>
static bool check_filter( InterpolationFilter* ref, InterpolationFilter* opt, unsigned width, unsigned height )
{
  static_assert( N == 2 || N == 4 || N == 6 || N == 8, "Supported taps: 2/4/6/8" );

  const unsigned padN = N == 6 ? 8 : N;

  std::string str_VerHor = isVertical ? "Ver" : "Hor";

  static constexpr unsigned bd = 10; // default bit-depth
  ClpRng clpRng{ ( int )bd };
  DimensionGenerator dim;
  InputGenerator<Pel> inp_gen{ bd, /*is_signed=*/false };

  // Max buffer size is ( height + 8 ) * srcStride.
  static constexpr unsigned BUF_SIZE = ( MAX_CU_SIZE + 8 ) * ( MAX_CU_SIZE + 8 );
  std::vector<Pel> src( BUF_SIZE );
  std::vector<Pel> dst_ref( BUF_SIZE );
  std::vector<Pel> dst_opt( BUF_SIZE );

  std::ostringstream sstm_test;
  sstm_test << "InterpolationFilter::filter" << str_VerHor << "_N" << N << "[" << isFirst << "][" << isLast << "]"
            << " width=" << width << " height=" << height;
  std::cout << "Testing " << sstm_test.str() << std::endl;

  const unsigned minSrcStride = isVertical ? width : width + padN - 1;
  const unsigned srcStride = dim.get( minSrcStride, MAX_CU_SIZE + 8 );
  const unsigned dstStride = dim.get( width, MAX_CU_SIZE + 8 );

  // Fill input buffers with unsigned data.
  std::generate( src.begin(), src.end(), inp_gen );

  const ptrdiff_t cStride = isVertical ? srcStride : 1;
  const ptrdiff_t src_offset = ( padN / 2 - 1 ) * cStride;

  unsigned frac, tapIdx;
  const TFilterCoeff* pCoeff;

  if( N == 8 )
  {
    tapIdx = 0;
    frac = dim.get( 0, LUMA_INTERPOLATION_FILTER_SUB_SAMPLE_POSITIONS - 1 );
    pCoeff = InterpolationFilter::m_lumaFilter[frac];
  }
  else if( N == 6 )
  {
    tapIdx = 0; // 6-tap coeffs are simply passed onto the 8-tap filters.
    frac = dim.get( 0, LUMA_INTERPOLATION_FILTER_SUB_SAMPLE_POSITIONS );
    pCoeff = frac == LUMA_INTERPOLATION_FILTER_SUB_SAMPLE_POSITIONS ? InterpolationFilter::m_lumaAltHpelIFilter
                                                                    : InterpolationFilter::m_lumaFilter4x4[frac];
  }
  else if( N == 4 )
  {
    tapIdx = 1;
    frac = dim.get( 0, LUMA_INTERPOLATION_FILTER_SUB_SAMPLE_POSITIONS - 1 );
    pCoeff = InterpolationFilter::m_chromaFilter[frac << 1];
  }
  else // N == 2
  {
    tapIdx = 2;
    frac = dim.get( 0, LUMA_INTERPOLATION_FILTER_SUB_SAMPLE_POSITIONS - 1 );
    pCoeff = InterpolationFilter::m_bilinearFilterPrec4[frac];
  }

  if( isVertical )
  {
    ref->m_filterVer[tapIdx][isFirst][isLast]( clpRng, src.data() + src_offset, ( ptrdiff_t )srcStride, dst_ref.data(),
                                               ( ptrdiff_t )dstStride, ( int )width, ( int )height, pCoeff );
    opt->m_filterVer[tapIdx][isFirst][isLast]( clpRng, src.data() + src_offset, ( ptrdiff_t )srcStride, dst_opt.data(),
                                               ( ptrdiff_t )dstStride, ( int )width, ( int )height, pCoeff );
  }
  else // Horizontal
  {
    ref->m_filterHor[tapIdx][isFirst][isLast]( clpRng, src.data() + src_offset, ( ptrdiff_t )srcStride, dst_ref.data(),
                                               ( ptrdiff_t )dstStride, ( int )width, ( int )height, pCoeff );
    opt->m_filterHor[tapIdx][isFirst][isLast]( clpRng, src.data() + src_offset, ( ptrdiff_t )srcStride, dst_opt.data(),
                                               ( ptrdiff_t )dstStride, ( int )width, ( int )height, pCoeff );
  }

  std::ostringstream sstm_subtest;
  sstm_subtest << sstm_test.str() << " srcStride=" << srcStride << " dstStride=" << dstStride << " frac=" << frac;

  return compare_values_2d( sstm_subtest.str(), dst_ref.data(), dst_opt.data(), height, dstStride );
}

template<bool isLast, unsigned width>
static bool check_filterWxH_N8( InterpolationFilter* ref, InterpolationFilter* opt, unsigned height,
                                unsigned num_cases )
{
  static_assert( width == 4 || width == 8 || width == 16, "Width must be either 4, 8, or 16" );

  static constexpr unsigned bd = 10; // Default bit-depth.
  ClpRng clpRng{ ( int )bd };
  DimensionGenerator dim;
  InputGenerator<Pel> inp_gen{ bd, /*is_signed=*/false };

  // Max buffer size for src is ( height + 7 ) * srcStride.
  std::vector<Pel> src( ( MAX_CU_SIZE + 7 ) * ( MAX_CU_SIZE + 7 ) );
  std::vector<Pel> dst_ref( MAX_CU_SIZE * MAX_CU_SIZE );
  std::vector<Pel> dst_opt( MAX_CU_SIZE * MAX_CU_SIZE );

  bool passed = true;

  std::ostringstream sstm_test;
  sstm_test << "InterpolationFilter::filter" << width << "x" << height << "[0][" << isLast << "]";
  std::cout << "Testing " << sstm_test.str() << std::endl;

  for( unsigned n = 0; n < num_cases; n++ )
  {
    unsigned srcStride = dim.get( width, MAX_CU_SIZE ) + 7; // srcStride >= width + 7
    unsigned dstStride = dim.get( width, MAX_CU_SIZE );

    const TFilterCoeff *pCoeffH, *pCoeffV;
    if( width == 4 )
    {
      unsigned hCoeff_idx = dim.get( 0, LUMA_INTERPOLATION_FILTER_SUB_SAMPLE_POSITIONS - 1 );
      unsigned vCoeff_idx = dim.get( 0, LUMA_INTERPOLATION_FILTER_SUB_SAMPLE_POSITIONS - 1 );
      pCoeffH = InterpolationFilter::m_lumaFilter4x4[hCoeff_idx];
      pCoeffV = InterpolationFilter::m_lumaFilter4x4[vCoeff_idx];
    }
    else // Include lumaAltHpelIFilter for other widths.
    {
      unsigned hCoeff_idx = dim.get( 0, LUMA_INTERPOLATION_FILTER_SUB_SAMPLE_POSITIONS );
      unsigned vCoeff_idx = dim.get( 0, LUMA_INTERPOLATION_FILTER_SUB_SAMPLE_POSITIONS );
      pCoeffH = hCoeff_idx == LUMA_INTERPOLATION_FILTER_SUB_SAMPLE_POSITIONS
                    ? InterpolationFilter::m_lumaAltHpelIFilter
                    : InterpolationFilter::m_lumaFilter[hCoeff_idx];
      pCoeffV = vCoeff_idx == LUMA_INTERPOLATION_FILTER_SUB_SAMPLE_POSITIONS
                    ? InterpolationFilter::m_lumaAltHpelIFilter
                    : InterpolationFilter::m_lumaFilter[vCoeff_idx];
    }

    // Fill input buffers with unsigned data.
    std::generate( src.begin(), src.end(), inp_gen );

    // Clear output blocks.
    std::fill( dst_ref.begin(), dst_ref.end(), 0 );
    std::fill( dst_opt.begin(), dst_opt.end(), 0 );

    ptrdiff_t src_offset = 3 * ( 1 + srcStride );

    if( width == 4 )
    {
      ref->m_filter4x4[0][isLast]( clpRng, src.data() + src_offset, ( ptrdiff_t )srcStride, dst_ref.data(),
                                   ( ptrdiff_t )dstStride, ( int )width, ( int )height, pCoeffH, pCoeffV );
      opt->m_filter4x4[0][isLast]( clpRng, src.data() + src_offset, ( ptrdiff_t )srcStride, dst_opt.data(),
                                   ( ptrdiff_t )dstStride, ( int )width, ( int )height, pCoeffH, pCoeffV );
    }
    else if( width == 8 )
    {
      ref->m_filter8xH[0][isLast]( clpRng, src.data() + src_offset, ( ptrdiff_t )srcStride, dst_ref.data(),
                                   ( ptrdiff_t )dstStride, ( int )width, ( int )height, pCoeffH, pCoeffV );
      opt->m_filter8xH[0][isLast]( clpRng, src.data() + src_offset, ( ptrdiff_t )srcStride, dst_opt.data(),
                                   ( ptrdiff_t )dstStride, ( int )width, ( int )height, pCoeffH, pCoeffV );
    }
    else // width == 16
    {
      ref->m_filter16xH[0][isLast]( clpRng, src.data() + src_offset, ( ptrdiff_t )srcStride, dst_ref.data(),
                                    ( ptrdiff_t )dstStride, ( int )width, ( int )height, pCoeffH, pCoeffV );
      opt->m_filter16xH[0][isLast]( clpRng, src.data() + src_offset, ( ptrdiff_t )srcStride, dst_opt.data(),
                                    ( ptrdiff_t )dstStride, ( int )width, ( int )height, pCoeffH, pCoeffV );
    }

    std::ostringstream sstm_subtest;
    sstm_subtest << sstm_test.str() << " srcStride=" << srcStride << " dstStride=" << dstStride;

    passed =
        compare_values_2d( sstm_subtest.str(), dst_ref.data(), dst_opt.data(), height, width, (unsigned)dstStride ) && passed;
  }

  return passed;
}

template<bool isLast, unsigned width>
static bool check_filterWxH_N4( InterpolationFilter* ref, InterpolationFilter* opt, unsigned height,
                                unsigned num_cases )
{
  static_assert( width == 4 || width == 8 || width == 16, "Width must be either 4, 8, or 16" );

  static constexpr unsigned bd = 10; // default bit-depth
  ClpRng clpRng{ ( int )bd };
  DimensionGenerator dim;
  InputGenerator<Pel> inp_gen{ bd, /*is_signed=*/false };

  std::vector<Pel> src( MAX_CU_SIZE * MAX_CU_SIZE );
  std::vector<Pel> dst_ref( MAX_CU_SIZE * MAX_CU_SIZE );
  std::vector<Pel> dst_opt( MAX_CU_SIZE * MAX_CU_SIZE );

  bool passed = true;

  std::ostringstream sstm_test;
  sstm_test << "InterpolationFilter::filter" << width << "x" << height << "[1][" << isLast << "]";
  std::cout << "Testing " << sstm_test.str() << std::endl;

  for( unsigned n = 0; n < num_cases; n++ )
  {
    unsigned srcStride = dim.get( width + 3, MAX_CU_SIZE ); // srcStride >= width + 3
    unsigned dstStride = dim.get( width, MAX_CU_SIZE );

    unsigned hCoeff_idx = dim.get( 0, CHROMA_INTERPOLATION_FILTER_SUB_SAMPLE_POSITIONS - 1 );
    unsigned vCoeff_idx = dim.get( 0, CHROMA_INTERPOLATION_FILTER_SUB_SAMPLE_POSITIONS - 1 );
    const TFilterCoeff* pCoeffH = InterpolationFilter::m_chromaFilter[hCoeff_idx];
    const TFilterCoeff* pCoeffV = InterpolationFilter::m_chromaFilter[vCoeff_idx];

    // Fill input buffers with unsigned data.
    std::generate( src.begin(), src.end(), inp_gen );

    // Clear output blocks.
    std::fill( dst_ref.begin(), dst_ref.end(), 0 );
    std::fill( dst_opt.begin(), dst_opt.end(), 0 );

    ptrdiff_t src_offset = 1 + srcStride;

    if( width == 4 )
    {
      ref->m_filter4x4[1][isLast]( clpRng, src.data() + src_offset, ( ptrdiff_t )srcStride, dst_ref.data(),
                                   ( ptrdiff_t )dstStride, ( int )width, ( int )height, pCoeffH, pCoeffV );
      opt->m_filter4x4[1][isLast]( clpRng, src.data() + src_offset, ( ptrdiff_t )srcStride, dst_opt.data(),
                                   ( ptrdiff_t )dstStride, ( int )width, ( int )height, pCoeffH, pCoeffV );
    }
    else if( width == 8 )
    {
      ref->m_filter8xH[1][isLast]( clpRng, src.data() + src_offset, ( ptrdiff_t )srcStride, dst_ref.data(),
                                   ( ptrdiff_t )dstStride, ( int )width, ( int )height, pCoeffH, pCoeffV );
      opt->m_filter8xH[1][isLast]( clpRng, src.data() + src_offset, ( ptrdiff_t )srcStride, dst_opt.data(),
                                   ( ptrdiff_t )dstStride, ( int )width, ( int )height, pCoeffH, pCoeffV );
    }
    else // width == 16
    {
      ref->m_filter16xH[1][isLast]( clpRng, src.data() + src_offset, ( ptrdiff_t )srcStride, dst_ref.data(),
                                    ( ptrdiff_t )dstStride, ( int )width, ( int )height, pCoeffH, pCoeffV );
      opt->m_filter16xH[1][isLast]( clpRng, src.data() + src_offset, ( ptrdiff_t )srcStride, dst_opt.data(),
                                    ( ptrdiff_t )dstStride, ( int )width, ( int )height, pCoeffH, pCoeffV );
    }

    std::ostringstream sstm_subtest;
    sstm_subtest << sstm_test.str() << " srcStride=" << srcStride << " dstStride=" << dstStride;

    passed =
        compare_values_2d( sstm_subtest.str(), dst_ref.data(), dst_opt.data(), height, width, dstStride ) && passed;
  }

  return passed;
}

template<bool isFirst, bool isLast>
static bool check_filterCopy( InterpolationFilter* ref, InterpolationFilter* opt, unsigned num_cases, bool biMCForDMVR )
{
  DimensionGenerator dim;

  // Scale buffer size to allow for width=(MAX_CU_SIZE + 4) if biMCForDMVR.
  static constexpr size_t buf_size = MAX_CU_SIZE * (MAX_CU_SIZE + 4);

  std::vector<Pel> src( buf_size );
  std::vector<Pel> dst_ref( buf_size );
  std::vector<Pel> dst_opt( buf_size );

  bool passed = true;

  // Test unsigned 8-bit and 10-bit.
  for( unsigned bd : { 8, 10 } )
  {
    ClpRng clpRng{ ( int )bd };
    InputGenerator<Pel> inp_gen{ bd, /*is_signed=*/false };

    std::ostringstream sstm_test;
    sstm_test << "InterpolationFilter::filterCopy[" << isFirst << "][" << isLast << "]"
              << " biMCForDMVR=" << std::boolalpha << biMCForDMVR << " bitDepth=" << bd;
    std::cout << "Testing " << sstm_test.str() << std::endl;

    for( unsigned n = 0; n < num_cases; n++ )
    {
      // In biMCForDMVR cases, width must be a multiple of eight, plus four.
      const unsigned height = dim.get( 1, MAX_CU_SIZE );
      const unsigned width  = biMCForDMVR ? dim.get( 0, MAX_CU_SIZE, 8 ) + 4 : dim.get( 1, MAX_CU_SIZE );

      // Extend stride maximum to ensure stride >= width if biMCForDMVR.
      const unsigned srcStride = dim.get( width, MAX_CU_SIZE + 4 );
      const unsigned dstStride = dim.get( width, MAX_CU_SIZE + 4 );

      // Fill input buffers with unsigned data.
      std::generate( src.begin(), src.end(), inp_gen );

      // Clear output blocks.
      std::fill( dst_ref.begin(), dst_ref.end(), 0 );
      std::fill( dst_opt.begin(), dst_opt.end(), 0 );

      ref->m_filterCopy[isFirst][isLast]( clpRng, src.data(), ( ptrdiff_t )srcStride, dst_ref.data(),
                                          ( ptrdiff_t )dstStride, ( int )width, ( int )height, biMCForDMVR );
      opt->m_filterCopy[isFirst][isLast]( clpRng, src.data(), ( ptrdiff_t )srcStride, dst_opt.data(),
                                          ( ptrdiff_t )dstStride, ( int )width, ( int )height, biMCForDMVR );

      std::ostringstream sstm_subtest;
      sstm_subtest << sstm_test.str() << " srcStride=" << srcStride << " dstStride=" << dstStride << " w=" << width
                   << " h=" << height;

      passed =
          compare_values_2d( sstm_subtest.str(), dst_ref.data(), dst_opt.data(), height, width, dstStride ) && passed;
    }
  }

  return passed;
}

static bool check_filterN2_2D( InterpolationFilter* ref, InterpolationFilter* opt, unsigned width, unsigned height,
                               unsigned num_cases )
{
  static constexpr unsigned bd = 10;
  ClpRng clpRng{ ( int )bd };
  DimensionGenerator dim;
  InputGenerator<Pel> inp_gen{ bd, /*is_signed=*/false };
  const int w = width + 4;  // Input width is the CU width + 4.
  const int h = height + 4; // Input height is the CU height + 4.

  const int bufferSize = ( MAX_CU_SIZE + 5 ) * ( MAX_CU_SIZE + 5 );
  std::vector<Pel> src( bufferSize );
  std::vector<Pel> dst_ref( bufferSize );
  std::vector<Pel> dst_opt( bufferSize );

  bool passed = true;

  std::ostringstream sstm_test;
  sstm_test << "InterpolationFilter::filterN2_2D " << width << "x" << height;
  std::cout << "Testing " << sstm_test.str() << std::endl;

  for( unsigned n = 0; n < num_cases; n++ )
  {
    unsigned srcStride = dim.get( w, MAX_CU_SIZE + 4 );
    unsigned dstStride = dim.get( w, MAX_CU_SIZE + 4 );

    unsigned fracX = dim.get( 0, LUMA_INTERPOLATION_FILTER_SUB_SAMPLE_POSITIONS - 1 );
    unsigned fracY = dim.get( 0, LUMA_INTERPOLATION_FILTER_SUB_SAMPLE_POSITIONS - 1 );
    const TFilterCoeff* ch = InterpolationFilter::m_bilinearFilterPrec4[fracX];
    const TFilterCoeff* cv = InterpolationFilter::m_bilinearFilterPrec4[fracY];

    std::generate( src.begin(), src.end(), inp_gen );
    std::fill( dst_ref.begin(), dst_ref.end(), 0 );
    std::fill( dst_opt.begin(), dst_opt.end(), 0 );

    ref->m_filterN2_2D( clpRng, src.data(), srcStride, dst_ref.data(), dstStride, w, h, ch, cv );
    opt->m_filterN2_2D( clpRng, src.data(), srcStride, dst_opt.data(), dstStride, w, h, ch, cv );

    std::ostringstream sstm_subtest;
    sstm_subtest << sstm_test.str() << " width=" << w << " height=" << h << " srcStride=" << srcStride
                 << " dstStride=" << dstStride << " fracX=" << fracX << " fracY=" << fracY;

    passed = compare_values_2d( sstm_subtest.str(), dst_ref.data(), dst_opt.data(), h, w, dstStride ) && passed;
  }

  return passed;
}

static bool test_InterpolationFilter()
{
  InterpolationFilter ref;
  InterpolationFilter opt;

  ref.initInterpolationFilter( /*enable=*/false );
  opt.initInterpolationFilter( /*enable=*/true );

  unsigned num_cases = NUM_CASES;
  bool passed = true;

  // filterHor and filterVer
  for( unsigned height : { 1, 4, 8, 16, 32, 64, 128 } )
  {
    for( unsigned width : { 1, 4, 8, 16, 32, 64, 128 } )
    {
      // Luma 6-tap
      passed = check_filter<6, false, true, false>( &ref, &opt, width, height + 5 ) && passed; // height + N - 1
      passed = check_filter<6, false, true, true>( &ref, &opt, width, height ) && passed;
      passed = check_filter<6, true, false, false>( &ref, &opt, width, height ) && passed;
      passed = check_filter<6, true, false, true>( &ref, &opt, width, height ) && passed;
      passed = check_filter<6, true, true, false>( &ref, &opt, width, height ) && passed;
      passed = check_filter<6, true, true, true>( &ref, &opt, width, height ) && passed;

      // Luma 8-tap
      passed = check_filter<8, false, true, false>( &ref, &opt, width, height + 7 ) && passed; // height + N - 1
      passed = check_filter<8, false, true, true>( &ref, &opt, width, height ) && passed;
      passed = check_filter<8, true, false, false>( &ref, &opt, width, height ) && passed;
      passed = check_filter<8, true, false, true>( &ref, &opt, width, height ) && passed;
      passed = check_filter<8, true, true, false>( &ref, &opt, width, height ) && passed;
      passed = check_filter<8, true, true, true>( &ref, &opt, width, height ) && passed;
    }
  }
  for( unsigned height : { 1, 2, 4, 8, 16, 32, 64, 128 } )
  {
    for( unsigned width : { 1, 2, 4, 8, 12, 16, 20, 24, 32, 64, 128 } )
    {
      // Chroma 4-tap
      passed = check_filter<4, false, true, false>( &ref, &opt, width, height + 3 ) && passed; // height + N - 1
      passed = check_filter<4, false, true, true>( &ref, &opt, width, height ) && passed;
      passed = check_filter<4, true, false, false>( &ref, &opt, width, height ) && passed;
      passed = check_filter<4, true, false, true>( &ref, &opt, width, height ) && passed;
      passed = check_filter<4, true, true, false>( &ref, &opt, width, height ) && passed;
      passed = check_filter<4, true, true, true>( &ref, &opt, width, height ) && passed;
    }
  }
  for( unsigned height : { 8, 16, 32, 64, 128 } )
  {
    for( unsigned width : { 8, 16, 32, 64, 128 } )
    {
      // Bilinear 2-tap: height and width are padded by four.
      passed = check_filter<2, false, true, false>( &ref, &opt, width + 4, height + 4 ) && passed;
      passed = check_filter<2, true, true, false>( &ref, &opt, width + 4, height + 4 ) && passed;
    }
  }

  // filterWxH_N8
  // The width = 4 case is only called with height = 4.
  passed = check_filterWxH_N8<false, 4>( &ref, &opt, 4, num_cases ) && passed;
  passed = check_filterWxH_N8<true, 4>( &ref, &opt, 4, num_cases ) && passed;
  for( unsigned height : { 4, 8, 16, 32, 64, 128 } )
  {
    passed = check_filterWxH_N8<false, 8>( &ref, &opt, height, num_cases ) && passed;
    passed = check_filterWxH_N8<true, 8>( &ref, &opt, height, num_cases ) && passed;
    passed = check_filterWxH_N8<false, 16>( &ref, &opt, height, num_cases ) && passed;
    passed = check_filterWxH_N8<true, 16>( &ref, &opt, height, num_cases ) && passed;
  }

  // filterWxH_N4
  // The width = 4 case is only called with height = 4.
  passed = check_filterWxH_N4<false, 4>( &ref, &opt, 4, num_cases ) && passed;
  passed = check_filterWxH_N4<true, 4>( &ref, &opt, 4, num_cases ) && passed;
  for( unsigned height : { 2, 4, 8, 16, 32 } )
  {
    passed = check_filterWxH_N4<false, 8>( &ref, &opt, height, num_cases ) && passed;
    passed = check_filterWxH_N4<true, 8>( &ref, &opt, height, num_cases ) && passed;
    passed = check_filterWxH_N4<false, 16>( &ref, &opt, height, num_cases ) && passed;
    passed = check_filterWxH_N4<true, 16>( &ref, &opt, height, num_cases ) && passed;
  }

  passed = check_filterCopy<false, false>( &ref, &opt, num_cases, false ) && passed;
  passed = check_filterCopy<false, true>( &ref, &opt, num_cases, false ) && passed;
  passed = check_filterCopy<true, false>( &ref, &opt, num_cases, false ) && passed;
  passed = check_filterCopy<true, true>( &ref, &opt, num_cases, false ) && passed;
  // The biMCForDMVR case for filterCopy only uses isFirst=true, isLast=false configuration.
  passed = check_filterCopy<true, false>( &ref, &opt, num_cases, true ) && passed;

  // filterN2_2D
  for( unsigned height : { 8, 16, 32, 64, 128 } )
  {
    for( unsigned width : { 8, 16, 32, 64, 128 } )
    {
      passed = check_filterN2_2D( &ref, &opt, width, height, num_cases ) && passed;
    }
  }

  return passed;
}
#endif // ENABLE_SIMD_OPT_MCIF

#if ENABLE_SIMD_OPT_BUFFER
static bool check_addAvg( PelBufferOps* ref, PelBufferOps* opt, unsigned num_cases )
{
  static constexpr unsigned bd = 10;
  ClpRng clpRng{ bd };
  DimensionGenerator dim;
  InputGenerator<Pel> inp_gen{ 16, false };
  const unsigned shiftNum = std::max<int>( 2, IF_INTERNAL_PREC - bd ) + 1;
  const int offset = ( 1 << ( shiftNum - 1 ) ) + 2 * IF_INTERNAL_OFFS;

  static constexpr size_t buf_size = MAX_CU_SIZE * MAX_CU_SIZE;

  // Use xMalloc to create aligned buffers.
  Pel* src0 = ( Pel* )xMalloc( Pel, buf_size );
  Pel* src1 = ( Pel* )xMalloc( Pel, buf_size );
  Pel* dest_ref = ( Pel* )xMalloc( Pel, buf_size );
  Pel* dest_opt = ( Pel* )xMalloc( Pel, buf_size );

  bool passed = true;

  // Test addAvg with strides.
  for( int height : { 4, 8, 16, 24, 32, 64 } )
  {
    for( int width : { 4, 8, 12, 16, 20, 24, 32, 40, 48, 64 } )
    {
      std::ostringstream sstm_test;
      sstm_test << "PelBufferOps::addAvg(strided)"
                << " w=" << width << " h=" << height;
      std::cout << "Testing " << sstm_test.str() << std::endl;

      for( unsigned n = 0; n < num_cases; n++ )
      {
        // Set random strides >= width.
        const int src0Stride = dim.get( width, MAX_CU_SIZE );
        const int src1Stride = dim.get( width, MAX_CU_SIZE );
        const int destStride = dim.get( width, MAX_CU_SIZE );

        // Fill input buffers with unsigned 16-bit data from generator.
        std::generate( src0, src0 + buf_size, inp_gen );
        std::generate( src1, src1 + buf_size, inp_gen );

        // Clear output blocks.
        memset( dest_ref, 0, buf_size * sizeof( Pel ) );
        memset( dest_opt, 0, buf_size * sizeof( Pel ) );

        if( ( width & 15 ) == 0 )
        {
          ref->addAvg16( src0, src0Stride, src1, src1Stride, dest_ref, destStride, width, height, shiftNum, offset,
                         clpRng );
          opt->addAvg16( src0, src0Stride, src1, src1Stride, dest_opt, destStride, width, height, shiftNum, offset,
                         clpRng );
        }
        else if( ( width & 7 ) == 0 )
        {
          ref->addAvg8( src0, src0Stride, src1, src1Stride, dest_ref, destStride, width, height, shiftNum, offset,
                        clpRng );
          opt->addAvg8( src0, src0Stride, src1, src1Stride, dest_opt, destStride, width, height, shiftNum, offset,
                        clpRng );
        }
        else if( ( width & 3 ) == 0 )
        {
          ref->addAvg4( src0, src0Stride, src1, src1Stride, dest_ref, destStride, width, height, shiftNum, offset,
                        clpRng );
          opt->addAvg4( src0, src0Stride, src1, src1Stride, dest_opt, destStride, width, height, shiftNum, offset,
                        clpRng );
        }
        else // Shouldn't come here.
        {
          THROW_FATAL( "Unsupported size" );
        }

        std::ostringstream sstm_subtest;
        sstm_subtest << sstm_test.str() << " src0Stride=" << src0Stride << " src1Stride=" << src1Stride
                     << " destStride=" << destStride;

        passed = compare_values_2d( sstm_subtest.str(), dest_ref, dest_opt, height, width, destStride ) && passed;
      }
    }
  }

  xFree( src0 );
  xFree( src1 );
  xFree( dest_ref );
  xFree( dest_opt );

  return passed;
}

static bool check_scaleSignal( PelBufferOps* ref, PelBufferOps* opt, unsigned num_cases )
{
  DimensionGenerator rng;
  InputGenerator<Pel> g{ 16 };   // residuals of any 16 bit value, so that the clipping is tested too
  bool passed = true;

  for( int bd : { 8, 10 } )
  {
    for( int w : { 1, 2, 3, 4, 6, 8, 12, 16, 32 } )
    {
      for( int h : { 1, 2, 4, 8, 16, 32 } )
      {
        printf( "Testing PelBufferOps::scaleSignal bd=%d w=%d h=%d\n", bd, w, h );
        for( unsigned i = 0; i < num_cases; ++i )
        {
          // the chroma residual scale is ( 1 << 11 ) * initCW / codewords, from 1 up to about 2^17
          const int scale = i == 0 ? 1 : i == 1 ? ( 1 << 17 ) : (int) rng.get( 1, 1 << 17 );

          // The rows are compared including the stride padding, so writes outside the block are detected.
          const ptrdiff_t stride = w + rng.get( 0, 8 );
          std::vector<Pel> bufRef( stride * h );
          std::generate( bufRef.begin(), bufRef.end(), g );
          std::vector<Pel> bufOpt = bufRef;

          ref->scaleSignal( bufRef.data(), stride, w, h, scale, bd );
          opt->scaleSignal( bufOpt.data(), stride, w, h, scale, bd );

          std::ostringstream sstm;
          sstm << "scaleSignal bd=" << bd << " w=" << w << " h=" << h << " scale=" << scale;
          passed = compare_values_2d( sstm.str(), bufRef.data(), bufOpt.data(), (unsigned) h, (unsigned) stride, (unsigned) stride ) && passed;
        }
      }
    }
  }
  return passed;
}

static bool check_applyLut( PelBufferOps* ref, PelBufferOps* opt, unsigned num_cases )
{
  DimensionGenerator rng;
  InputGenerator<TCoeff> g{ 14, /*is_signed=*/false };
  bool passed = true;

  static constexpr size_t buf_size = MAX_CU_SIZE * MAX_CU_SIZE;
  Pel* src_ref = ( Pel* )xMalloc( Pel, buf_size );
  Pel* src_opt = ( Pel* )xMalloc( Pel, buf_size );
  Pel* lut = ( Pel* )xMalloc( Pel, UINT16_MAX );

  for( unsigned w : { 8, 16, 32, 64, 128 } )
  {
    for( unsigned h : { 8, 16, 32, 64, 80, 96, 112, 128 } )
    {
      printf( "Testing PelBufferOps::applyLut=%d h=%d\n", w, h );
      for( unsigned i = 0; i < num_cases; ++i )
      {
        unsigned stride = rng.get( w, MAX_CU_SIZE, w );

        std::ostringstream sstm;
        sstm << "applyLut stride=" << stride << " w=" << w << " h=" << h;

        std::generate( src_ref, src_ref + buf_size, g );
        std::memcpy( src_opt, src_ref, sizeof( Pel ) * buf_size );
        std::generate( lut, lut + UINT16_MAX, g );

        ref->applyLut( src_ref, stride, w, h, lut );
        opt->applyLut( src_opt, stride, w, h, lut );

        passed = compare_values_2d( sstm.str(), src_ref, src_opt, h, w, stride ) && passed;
      }
    }
  }

  xFree( src_ref );
  xFree( src_opt );
  xFree( lut );
  return passed;
}

static bool check_reco( PelBufferOps* ref, PelBufferOps* opt, unsigned num_cases )
{
  DimensionGenerator dim;

  static constexpr size_t buf_size = MAX_CU_SIZE * MAX_CU_SIZE;

  std::vector<Pel> src0( buf_size );
  std::vector<Pel> src1( buf_size );
  std::vector<Pel> dest_ref( buf_size );
  std::vector<Pel> dest_opt( buf_size );

  bool passed = true;

  for( unsigned bd : { 8, 10 } )
  {
    ClpRng clpRng{ ( int )bd };
    InputGenerator<Pel> src0_gen{ bd, /*is_signed=*/false };
    // src1 holds signed residual, use range wider than the bit depth to exercise reconstruction clipping.
    InputGenerator<Pel> src1_gen{ bd + 2, /*is_signed=*/true };

    for( int height : { 1, 2, 4, 8, 16, 32, 64 } )
    {
      for( int width : { 4, 8, 16, 32, 64 } )
      {
        std::ostringstream sstm_test;
        sstm_test << "PelBufferOps::reco" << " bd=" << bd << " w=" << width << " h=" << height;
        std::cout << "Testing " << sstm_test.str() << std::endl;

        for( unsigned n = 0; n < num_cases; n++ )
        {
          const ptrdiff_t src0Stride = dim.get( width, MAX_CU_SIZE );
          const ptrdiff_t src1Stride = dim.get( width, MAX_CU_SIZE );
          const ptrdiff_t destStride = dim.get( width, MAX_CU_SIZE );

          std::generate( src0.begin(), src0.end(), src0_gen );
          std::generate( src1.begin(), src1.end(), src1_gen );

          if( ( width & 7 ) == 0 )
          {
            ref->reco8( src0.data(), src0Stride, src1.data(), src1Stride, dest_ref.data(), destStride, width, height,
                        clpRng );
            opt->reco8( src0.data(), src0Stride, src1.data(), src1Stride, dest_opt.data(), destStride, width, height,
                        clpRng );
          }
          else if( ( width & 3 ) == 0 )
          {
            ref->reco4( src0.data(), src0Stride, src1.data(), src1Stride, dest_ref.data(), destStride, width, height,
                        clpRng );
            opt->reco4( src0.data(), src0Stride, src1.data(), src1Stride, dest_opt.data(), destStride, width, height,
                        clpRng );
          }

          std::ostringstream sstm_subtest;
          sstm_subtest << sstm_test.str() << " src0Stride=" << src0Stride << " src1Stride=" << src1Stride
                       << " destStride=" << destStride;

          passed = compare_values_2d( sstm_subtest.str(), dest_ref.data(), dest_opt.data(), height, width,
                                      ( unsigned )destStride ) &&
                   passed;
        }
      }
    }
  }

  return passed;
}

static bool check_one_rspFwdCore( PelBufferOps* ref, PelBufferOps* opt, unsigned num_cases, unsigned width,
                                  unsigned height, unsigned bd )
{
  DimensionGenerator dim;
  InputGenerator<Pel> inp_gen{ bd, /*is_signed=*/false };

  const unsigned reshapeLUTSize = 1 << bd;
  const Pel initCW = reshapeLUTSize / PIC_CODE_CW_BINS; // bd=8:16, bd=10:64

  static constexpr size_t size = MAX_CU_SIZE * MAX_CU_SIZE;

  std::vector<Pel> src_ref( size );
  std::vector<Pel> src_opt( size );

  std::vector<Pel> LmcsPivot( PIC_CODE_CW_BINS + 1 );
  std::vector<Pel> ScaleCoeff( PIC_CODE_CW_BINS );
  std::vector<Pel> InputPivot( PIC_CODE_CW_BINS + 1 );

  bool passed = true;

  std::ostringstream sstm_test;
  sstm_test << "rspFwdCore w=" << width << " h=" << height << " bd=" << bd;
  std::cout << "Testing " << sstm_test.str() << std::endl;

  for( unsigned n = 0; n < num_cases; n++ )
  {
    std::generate( src_ref.begin(), src_ref.end(), inp_gen );
    src_opt = src_ref;

    std::generate( LmcsPivot.begin(), LmcsPivot.end(), inp_gen );
    std::generate( ScaleCoeff.begin(), ScaleCoeff.end(), inp_gen );
    std::generate( InputPivot.begin(), InputPivot.end(), inp_gen );

    // Set random strides >= width.
    const unsigned stride = dim.get( width, MAX_CU_SIZE );

    opt->rspFwd( src_ref.data(), ( ptrdiff_t )stride, ( int )width, ( int )height, ( int )bd, initCW, LmcsPivot.data(),
                 ScaleCoeff.data(), InputPivot.data() );
    ref->rspFwd( src_opt.data(), ( ptrdiff_t )stride, ( int )width, ( int )height, ( int )bd, initCW, LmcsPivot.data(),
                 ScaleCoeff.data(), InputPivot.data() );

    std::ostringstream sstm_subtest;
    sstm_subtest << sstm_test.str() << " stride=" << stride;

    passed = compare_values_2d( sstm_subtest.str(), src_ref.data(), src_opt.data(), height, width, stride ) && passed;
  }

  return passed;
}

bool check_rspFwdCore( PelBufferOps* ref, PelBufferOps* opt, unsigned num_cases )
{
  bool passed = true;

  for( unsigned height : { 4, 8, 16, 32, 64, 128 } )
  {
    for( unsigned width : { 4, 8, 16, 32, 64, 128 } )
    {
      for( unsigned bd : { 8, 10 } )
      {
        passed = check_one_rspFwdCore( ref, opt, num_cases, width, height, bd ) && passed;
      }
    }
  }

  return passed;
}

static bool check_copyBuffer( PelBufferOps* ref, PelBufferOps* opt, unsigned num_cases )
{
  DimensionGenerator dim;
  bool passed = true;

  // row lengths in bytes: those of blocks of 16 bit samples (multiples of 32, 16, 8) and other lengths
  for( int width : { 2, 4, 6, 8, 12, 16, 24, 32, 48, 64, 96, 128, 160, 256 } )
  {
    for( int height : { 1, 2, 3, 4, 8, 16, 64 } )
    {
      std::ostringstream sstm_test;
      sstm_test << "PelBufferOps::copyBuffer w=" << width << " h=" << height;
      std::cout << "Testing " << sstm_test.str() << std::endl;

      for( unsigned n = 0; n < num_cases; n++ )
      {
        // equal strides as well, which copy the whole block at once
        const bool      packed    = n == 0;
        const ptrdiff_t srcStride = packed ? width : dim.get( width, 2 * MAX_CU_SIZE );
        const ptrdiff_t dstStride = packed ? width : dim.get( width, 2 * MAX_CU_SIZE );

        std::vector<char> src( srcStride * height );
        for( auto& c : src )
        {
          c = ( char ) rand();
        }
        // the destination keeps its other bytes, so writes outside the rows are found too
        std::vector<char> dstRef( dstStride * height );
        for( auto& c : dstRef )
        {
          c = ( char ) rand();
        }
        std::vector<char> dstOpt = dstRef;

        ref->copyBuffer( src.data(), srcStride, dstRef.data(), dstStride, width, height );
        opt->copyBuffer( src.data(), srcStride, dstOpt.data(), dstStride, width, height );

        if( dstRef != dstOpt )
        {
          std::cout << "failed: " << sstm_test.str() << " srcStride=" << srcStride << " dstStride=" << dstStride << std::endl;
          passed = false;
        }
      }
    }
  }

  return passed;
}

static bool check_fillN_MotionInfo( PelBufferOps* ref, PelBufferOps* opt, unsigned num_cases )
{
  DimensionGenerator rng;
  bool passed = true;

  const auto sameEntry = []( const MotionInfo& a, const MotionInfo& b )
  {
    return a.mv[0].hor == b.mv[0].hor && a.mv[0].ver == b.mv[0].ver && a.mv[1].hor == b.mv[1].hor &&
           a.mv[1].ver == b.mv[1].ver && a.miRefIdx[0] == b.miRefIdx[0] && a.miRefIdx[1] == b.miRefIdx[1];
  };

  // sizes in 4x4 units, up to a 128x128 CTU
  for( int w = 1; w <= 32; w++ )
  {
    for( int h : { 1, 2, 3, 4, 8, 16, 32 } )
    {
      printf( "Testing PelBufferOps::fillN_MotionInfo w=%d h=%d\n", w, h );
      for( unsigned i = 0; i < num_cases; ++i )
      {
        // contiguous rows (a block as wide as the buffer) and rows with a gap between them
        const ptrdiff_t stride = i == 0 ? w : rng.get( w, 40 );

        // distinct entries around the block show writes outside of it
        std::vector<MotionInfo> bufRef( stride * h + 8 );
        for( size_t n = 0; n < bufRef.size(); n++ )
        {
          bufRef[n].mv[0]       = Mv( (int) n, -(int) n );
          bufRef[n].miRefIdx[0] = (int8_t) ( n & 15 );
        }
        std::vector<MotionInfo> bufOpt = bufRef;

        MotionInfo val;
        val.mv[0]       = Mv( (int) rng.get( 0, 1 << 17 ) - ( 1 << 16 ), (int) rng.get( 0, 1 << 17 ) - ( 1 << 16 ) );
        val.mv[1]       = Mv( (int) rng.get( 0, 1 << 17 ) - ( 1 << 16 ), (int) rng.get( 0, 1 << 17 ) - ( 1 << 16 ) );
        val.miRefIdx[0] = (int8_t) ( (int) rng.get( 0, 16 ) - 1 );
        val.miRefIdx[1] = (int8_t) ( (int) rng.get( 0, 16 ) - 1 );

        ref->fillN_MotionInfo( bufRef.data() + 4, stride, w, h, val );
        opt->fillN_MotionInfo( bufOpt.data() + 4, stride, w, h, val );

        for( size_t n = 0; n < bufRef.size(); n++ )
        {
          if( !sameEntry( bufRef[n], bufOpt[n] ) )
          {
            printf( "failed: fillN_MotionInfo w=%d h=%d stride=%d: entry %d differs\n", w, h, (int) stride, (int) n );
            passed = false;
            break;
          }
        }
      }
    }
  }

  return passed;
}

static bool check_sampleRateConv( PelBufferOps* ref, PelBufferOps* opt, unsigned num_cases )
{
  static constexpr int bd = 10;
  InputGenerator<Pel>  inp_gen{ bd, /*is_signed=*/false };
  DimensionGenerator   dim;
  bool passed = true;

  for( const bool luma : { true, false } )
  {
    std::ostringstream sstm_test;
    sstm_test << "PelBufferOps::sampleRateConv luma=" << luma;
    std::cout << "Testing " << sstm_test.str() << std::endl;

    for( unsigned n = 0; n < num_cases; n++ )
    {
      const int w  = dim.get( 8, 64 );
      const int h  = dim.get( 8, 64 );
      const int dw = dim.get( w, 2 * w );
      const int dh = dim.get( h, 2 * h );
      const std::pair<int, int> ratio{ ( ( w << SCALE_RATIO_BITS ) + dw / 2 ) / dw, ( ( h << SCALE_RATIO_BITS ) + dh / 2 ) / dh };
      const std::pair<int, int> compScale{ luma ? 0 : 1, luma ? 0 : 1 };

      std::vector<Pel> src( w * h ), dstRef( dw * dh ), dstOpt( dw * dh );
      std::generate( src.begin(), src.end(), inp_gen );

      ref->sampleRateConv( ratio, compScale, src.data(), w, w, h, 0, 0, dstRef.data(), dw, dw, dh, 0, 0, bd, luma, luma, luma );
      opt->sampleRateConv( ratio, compScale, src.data(), w, w, h, 0, 0, dstOpt.data(), dw, dw, dh, 0, 0, bd, luma, luma, luma );

      sstm_test << " " << w << "x" << h << "->" << dw << "x" << dh;
      passed = compare_values_2d( sstm_test.str(), dstRef.data(), dstOpt.data(), dh, dw ) && passed;
      sstm_test.str( luma ? "PelBufferOps::sampleRateConv luma=1" : "PelBufferOps::sampleRateConv luma=0" );
      sstm_test.seekp( 0, std::ios::end );
    }
  }

  return passed;
}

static bool test_PelBufferOps()
{
  PelBufferOps ref;
  PelBufferOps opt;

#if defined( TARGET_SIMD_X86 )
  opt.initPelBufOpsX86();
#endif
#if defined( TARGET_SIMD_ARM )
  opt.initPelBufOpsARM();
#endif

  unsigned num_cases = NUM_CASES;
  bool passed = true;

  passed = check_addAvg( &ref, &opt, num_cases ) && passed;
  passed = check_reco( &ref, &opt, num_cases ) && passed;
  passed = check_rspFwdCore( &ref, &opt, num_cases ) && passed;
  passed = check_scaleSignal( &ref, &opt, num_cases ) && passed;
  passed = check_applyLut( &ref, &opt, num_cases ) && passed;
  passed = check_copyBuffer( &ref, &opt, num_cases ) && passed;
  passed = check_fillN_MotionInfo( &ref, &opt, num_cases ) && passed;
  passed = check_sampleRateConv( &ref, &opt, num_cases ) && passed;

  return passed;
}
#endif // ENABLE_SIMD_OPT_BUFFER

static bool test_RescalePlane()
{
  static constexpr int w = 20, h = 12, dw = 40, dh = 24, pad = 4;

  InputGenerator<uint8_t> inp_gen{ 8, /*is_signed=*/false };
  std::vector<uint8_t> src8( ( w + pad ) * h ), dst8( ( dw + pad ) * dh );
  std::generate( src8.begin(), src8.end(), inp_gen );
  std::vector<Pel> src16( src8.begin(), src8.end() ), dst16( ( dw + pad ) * dh );

  auto plane = []( void* ptr, unsigned width, unsigned height, unsigned bytes )
  {
    vvdecPlane p{};
    p.ptr            = static_cast<unsigned char*>( ptr );
    p.width          = width;
    p.height         = height;
    p.stride         = ( width + pad ) * bytes;
    p.bytesPerSample = bytes;
    return p;
  };

  bool passed = true;
  for( int comp = 0; comp < 2; comp++ )
  {
    std::cout << "Testing rescalePlane 8 bit comp=" << comp << std::endl;
    vvdecPlane d8  = plane( dst8.data(), dw, dh, 1 );
    vvdecPlane d16 = plane( dst16.data(), dw, dh, 2 );
    rescalePlane( plane( src16.data(), w, h, 2 ), d16, comp, VVDEC_CF_YUV420_PLANAR, 8, true, false );
    rescalePlane( plane( src8.data(), w, h, 1 ), d8, comp, VVDEC_CF_YUV420_PLANAR, 8, true, false );
    const std::vector<Pel> res( dst8.begin(), dst8.end() );
    passed = compare_values_2d( "rescalePlane", dst16.data(), res.data(), dh, dw + pad ) && passed;
  }
  return passed;
}

#if ENABLE_SIMD_OPT_INTER
template<typename G>
static bool check_one_gradFilter( InterPrediction* ref, InterPrediction* opt, int width, int height, int srcStride,
                                  int gradStride, G input_generator, bool padding )
{
  std::ostringstream sstm;
  sstm << "gradFilter width=" << width << " height=" << height << " padding=" << padding;

  int srcSize;
  int gradSize;

  if( padding )
  {
    srcSize = height * srcStride;
    gradSize = height * gradStride;
  }
  else
  {
    srcSize = ( height + 2 ) * srcStride;
    gradSize = height * gradStride;
  }

  std::vector<Pel> src_1( srcSize );
  std::vector<Pel> src_2( srcSize );

  std::vector<Pel> gradX_ref( gradSize );
  std::vector<Pel> gradY_ref( gradSize );
  std::vector<Pel> gradX_opt( gradSize );
  std::vector<Pel> gradY_opt( gradSize );

  std::generate( src_1.begin(), src_1.end(), input_generator );
  src_2 = src_1;

  Pel* srcPtr_1 = padding ? src_1.data() : src_1.data() + srcStride + 1;
  Pel* srcPtr_2 = padding ? src_2.data() : src_2.data() + srcStride + 1;

  const int bitDepth = 10; // Unused in gradFilter.

  if( padding )
  {
    ref->BioGradFilter( srcPtr_1, srcStride, width, height, gradStride, gradX_ref.data(), gradY_ref.data(), bitDepth );
    opt->BioGradFilter( srcPtr_2, srcStride, width, height, gradStride, gradX_opt.data(), gradY_opt.data(), bitDepth );
  }
  else
  {
    ref->profGradFilter( srcPtr_1, srcStride, width, height, gradStride, gradX_ref.data(), gradY_ref.data(), bitDepth );
    opt->profGradFilter( srcPtr_2, srcStride, width, height, gradStride, gradX_opt.data(), gradY_opt.data(), bitDepth );
  }

  bool res_gradX =
      compare_values_1d( "Incorrect gradX buffer in " + sstm.str(), gradX_ref.data(), gradX_opt.data(), gradSize );
  bool res_gradY =
      compare_values_1d( "Incorrect gradY buffer in " + sstm.str(), gradY_ref.data(), gradY_opt.data(), gradSize );
  bool res_src = compare_values_1d( "Incorrect src buffer in " + sstm.str(), src_1.data(), src_2.data(), srcSize );

  return res_gradX && res_gradY && res_src;
}

template<typename G>
static bool check_one_biOptFlow( InterPrediction* ref, InterPrediction* opt, int width, int height, ptrdiff_t dstStride,
                                 int shiftNum, int offset, int limit, const ClpRng& clpRng, unsigned bitDepth,
                                 G input_generator )
{
  CHECK( width % 8, "Width must be a multiple of eight" );
  CHECK( height % 8, "Height must be a multiple of eight" );

  std::ostringstream sstm;
  sstm << "BiOptFlow width=" << width << " height=" << height << " shift=" << shiftNum << " offset=" << offset
       << " limit=" << limit;

  int stridePredMC = width + BIO_ALIGN_SIZE;

  // Copied from m_bdofBlock definition in InterPrediction.h.
  constexpr int BDOF_BLOCK_SIZE = ( MAX_BDOF_APPLICATION_REGION + ( 2 * BIO_ALIGN_SIZE + BIO_ALIGN_SIZE ) + 16 ) *
                                  ( MAX_BDOF_APPLICATION_REGION + ( 2 * BIO_EXTEND_SIZE + 2 ) + 2 );

  std::vector<Pel> srcY0( BDOF_BLOCK_SIZE );
  std::vector<Pel> srcY1( BDOF_BLOCK_SIZE );
  std::vector<Pel> gradX0( BIO_TEMP_BUFFER_SIZE );
  std::vector<Pel> gradX1( BIO_TEMP_BUFFER_SIZE );
  std::vector<Pel> gradY0( BIO_TEMP_BUFFER_SIZE );
  std::vector<Pel> gradY1( BIO_TEMP_BUFFER_SIZE );
  std::vector<Pel> dstYref( dstStride * height );
  std::vector<Pel> dstYopt( dstStride * height );

  std::generate( srcY0.begin(), srcY0.end(), input_generator );
  std::generate( srcY1.begin(), srcY1.end(), input_generator );
  std::generate( gradX0.begin(), gradX0.end(), input_generator );
  std::generate( gradX1.begin(), gradX1.end(), input_generator );
  std::generate( gradY0.begin(), gradY0.end(), input_generator );
  std::generate( gradY1.begin(), gradY1.end(), input_generator );

  const Pel* src0 = srcY0.data() + stridePredMC;
  const Pel* src1 = srcY1.data() + stridePredMC;

  ref->BiOptFlow( src0, src1, gradX0.data(), gradX1.data(), gradY0.data(), gradX1.data(), width, height, dstYref.data(),
                  dstStride, shiftNum, offset, limit, clpRng, bitDepth );

  opt->BiOptFlow( src0, src1, gradX0.data(), gradX1.data(), gradY0.data(), gradX1.data(), width, height, dstYopt.data(),
                  dstStride, shiftNum, offset, limit, clpRng, bitDepth );

  return compare_values_2d( sstm.str(), dstYref.data(), dstYopt.data(), height, ( unsigned )dstStride );
}

static bool check_biOptFlow( InterPrediction* ref, InterPrediction* opt, unsigned num_cases, int width, int height )
{
  printf( "Testing InterPrediction::BiOptFlow w=%d h=%d\n", width, height );
  DimensionGenerator rng;

  for( unsigned i = 0; i < num_cases; ++i )
  {
    // Width is either 8 or 16.
    // DstStride is a multiple of eight in the range width to 128 inclusive.
    unsigned dstStride = rng.get( width, 128, 8 );

    for( int bitDepth : { 8, 10 } )
    {
      InputGenerator<Pel> g{ ( unsigned )bitDepth };
      const int shiftNum = IF_INTERNAL_PREC + 1 - bitDepth;
      const int offset = ( 1 << ( shiftNum - 1 ) ) + 2 * IF_INTERNAL_OFFS;
      const int limit = ( 1 << 4 ) - 1;
      ClpRng clpRng{ bitDepth };

      if( !check_one_biOptFlow( ref, opt, width, height, dstStride, shiftNum, offset, limit, clpRng, bitDepth, g ) )
      {
        return false;
      }
    }
  }

  return true;
}

struct GradFilterParameter
{
  int width, height, srcStride, gradStride;
  bool padding;
};

static constexpr GradFilterParameter gradFilter_parameters[] = {
    { 10, 18, 16, 16, true },
    { 18, 10, 24, 24, true },
    { 18, 18, 24, 24, true },
    { 4, 4, 6, 4, false },
};

static bool check_gradFilter( InterPrediction* ref, InterPrediction* opt, unsigned num_cases )
{
  InputGenerator<Pel> g{ 14 }; // Signed 14 bit.

  bool passed = true;

  for( const auto& test : gradFilter_parameters )
  {
    printf( "Testing InterPred::gradFilter w=%d h=%d padding=%d\n", test.width, test.height, test.padding );
    for( unsigned i = 0; i < num_cases; ++i )
    {
      passed =
          check_one_gradFilter( ref, opt, test.width, test.height, test.srcStride, test.gradStride, g, test.padding ) &&
          passed;
    }
  }

  return passed;
}

static bool check_one_prefetchPad( const InterPrediction* ref, const InterPrediction* opt, int width, int height,
                                   ptrdiff_t srcStride, ptrdiff_t dstStride, int prefetchPadIdx, int padSize )
{
  std::ostringstream sstm;
  sstm << "xPrefetchPad width=" << width << " height=" << height << " padSize=" << padSize;

  InputGenerator<Pel> g{ 14 };
  std::vector<Pel> src( srcStride * height );

  int dstHeight = height + 2 * padSize;
  std::vector<Pel> dst_ref( dstStride * dstHeight );
  std::vector<Pel> dst_opt( dstStride * dstHeight );

  std::generate( src.begin(), src.end(), g );

  // Calculate pointer to actual image area in destination.
  Pel* dst_ref_img = dst_ref.data() + padSize * dstStride + padSize;
  Pel* dst_opt_img = dst_opt.data() + padSize * dstStride + padSize;

  ref->prefetchPad[prefetchPadIdx]( src.data(), srcStride, dst_ref_img, dstStride, width, height );
  opt->prefetchPad[prefetchPadIdx]( src.data(), srcStride, dst_opt_img, dstStride, width, height );

  const int checkWidth = width + 2 * padSize;
  return compare_values_2d( sstm.str(), dst_ref.data(), dst_opt.data(), dstHeight, checkWidth, ( unsigned )dstStride );
}

static bool check_prefetchPad( const InterPrediction* ref, const InterPrediction* opt, unsigned num_cases, int width,
                               int height, int prefetchPadIdx, int padSize )
{
  printf( "Testing InterPrediction::xPrefetchPad w=%d h=%d padSize=%d\n", width, height, padSize );
  DimensionGenerator rng;

  for( unsigned i = 0; i < num_cases; ++i )
  {
    ptrdiff_t srcStride = rng.get( width + 8, 128 );
    ptrdiff_t dstStride = rng.get( width + 2 * padSize + 8, 128 );

    if( !check_one_prefetchPad( ref, opt, width, height, srcStride, dstStride, prefetchPadIdx, padSize ) )
    {
      return false;
    }
  }

  return true;
}

static bool test_InterPrediction()
{
  RdCost pcRdCost;
  unsigned num_cases = NUM_CASES;
  bool passed = true;

  // The value of these do not affect gradFilter,
  // it is only needed for initialization.
  ChromaFormat chromaFormatIDC = CHROMA_444;
  const int ctuSize = 1;

  InterPrediction ref;
  InterPrediction opt;
  ref.init( &pcRdCost, chromaFormatIDC, ctuSize, /*enableOpt=*/false );
  opt.init( &pcRdCost, chromaFormatIDC, ctuSize, /*enableOpt=*/true );

  passed = check_biOptFlow( &ref, &opt, num_cases, 8, 16 ) && passed;
  passed = check_biOptFlow( &ref, &opt, num_cases, 16, 8 ) && passed;
  passed = check_biOptFlow( &ref, &opt, num_cases, 16, 16 ) && passed;

  passed = check_gradFilter( &ref, &opt, num_cases ) && passed;

  // Test prefetchPad[2] where padSize=1.
  for( unsigned width : { 7, 11 } )
  {
    for( unsigned height : { 7, 11 } )
    {
      passed = check_prefetchPad( &ref, &opt, num_cases, width, height, 2, 1 ) && passed;
    }
  }

  // Test prefetchPad[0] where padSize=2.
  for( unsigned width : { 15, 23 } )
  {
    for( unsigned height : { 15, 23 } )
    {
      passed = check_prefetchPad( &ref, &opt, num_cases, width, height, 0, 2 ) && passed;
    }
  }

  return passed;
}
#endif // ENABLE_SIMD_OPT_INTER

#if ENABLE_SIMD_OPT_DIST

static bool check_SAD( RdCost* ref, RdCost* opt, unsigned num_cases, int width, int height )
{
  std::ostringstream sstm;
  sstm << "RdCost::xGetSAD" << width << " w=" << width << " h=" << height;
  printf( "Testing %s\n", sstm.str().c_str() );

  DimensionGenerator rng;
  InputGenerator<Pel> inp_gen{ 10, /*is_signed=*/false };

  bool passed = true;
  for( unsigned i = 0; i < num_cases; i++ )
  {
    int stride = rng.get( width, 1024 );

    // subShift is always 1 in real decodings (set in InterPrediction::xProcessDMVR).
    constexpr int subShift = 1;

    std::vector<Pel> orgBuf( stride * height );
    std::vector<Pel> curBuf( stride * height );

    std::generate( orgBuf.begin(), orgBuf.end(), inp_gen );
    std::generate( curBuf.begin(), curBuf.end(), inp_gen );

    DistParam dtRef, dtOpt;
    ref->setDistParam( dtRef, orgBuf.data(), curBuf.data(), stride, stride, /*bitDepth=*/10, width, height, subShift );
    opt->setDistParam( dtOpt, orgBuf.data(), curBuf.data(), stride, stride, /*bitDepth=*/10, width, height, subShift );

    Distortion sum_ref = dtRef.distFunc( dtRef );
    Distortion sum_opt = dtOpt.distFunc( dtOpt );

    passed = compare_value( sstm.str(), sum_ref, sum_opt ) && passed;
  }
  return passed;
}

static bool check_SADX5( RdCost* ref, RdCost* opt, unsigned num_cases, int width, int height, bool isCalCentrePos )
{
  std::ostringstream sstm;
  sstm << "RdCost::xGetSAD" << width << "X5"
       << " w=" << width << " h=" << height << " isCalCentrePos=" << std::boolalpha << isCalCentrePos;
  printf( "Testing %s\n", sstm.str().c_str() );

  DimensionGenerator rng;
  InputGenerator<Pel> inp_gen{ 10, /*is_signed=*/false };

  constexpr int kMargin = 4; // per-row horizontal margin (X5 kernel moves the ptr +/-4).

  bool passed = true;
  for( unsigned i = 0; i < num_cases; i++ )
  {
    // subShift is always 1 in real decodings (set in InterPrediction::xProcessDMVR).
    constexpr int subShift = 1;
    const int minStride = width + 2 * kMargin;
    const int stride = rng.get( minStride, 1024 );

    std::vector<Pel> orgBuf( stride * height );
    std::vector<Pel> curBuf( stride * height );

    std::generate( orgBuf.begin(), orgBuf.end(), inp_gen );
    std::generate( curBuf.begin(), curBuf.end(), inp_gen );

    const Pel* orgPtr = orgBuf.data() + kMargin;
    const Pel* curPtr = curBuf.data() + kMargin;

    DistParam dtRef;
    DistParam dtOpt;
    ref->setDistParam( dtRef, orgPtr, curPtr, stride, stride, /*bitDepth=*/10, width, height, subShift );
    opt->setDistParam( dtOpt, orgPtr, curPtr, stride, stride, /*bitDepth=*/10, width, height, subShift );

    std::array<Distortion, 5> costRef;
    std::array<Distortion, 5> costOpt;

    dtRef.distFuncX5( dtRef, costRef.data(), isCalCentrePos );
    dtOpt.distFuncX5( dtOpt, costOpt.data(), isCalCentrePos );

    for( int k = 0; k < 5; k++ )
    {
      if( !isCalCentrePos && k == 2 )
      {
        continue;
      }
      passed = compare_value( sstm.str(), costRef[k], costOpt[k] ) && passed;
    }
  }
  return passed;
}

static bool test_RdCost()
{
  RdCost ref{ /*enableOpt=*/false };
  RdCost opt{ /*enableOpt=*/true };

  unsigned num_cases = NUM_CASES;
  bool passed = true;
  std::array<int, 2> dims = { 8, 16 };

  for( int h : dims )
  {
    for( int w : dims )
    {
      passed = check_SAD( &ref, &opt, num_cases, w, h ) && passed;

      passed = check_SADX5( &ref, &opt, num_cases, w, h, /*isCalCentrePos=*/true ) && passed;
      passed = check_SADX5( &ref, &opt, num_cases, w, h, /*isCalCentrePos=*/false ) && passed;
    }
  }
  return passed;
}
#endif // ENABLE_SIMD_OPT_DIST

#if ENABLE_SIMD_OPT_SAO
struct SaoAvailCase
{
  bool left;
  bool right;
  bool above;
  bool below;
  const char* name;
};

struct SaoVirtualBoundaryCase
{
  unsigned numVertical;
  unsigned numHorizontal;
  enum Placement
  {
    Middle,
    NearEdge,
    BlockStart,
    BlockEnd,
  } placement;
  const char* name;
};

static void fillVirtualBoundaryPositions( int positions[2], int& numPositions, unsigned size, unsigned numRequested,
                                          SaoVirtualBoundaryCase::Placement placement )
{
  CHECK( numRequested > 2, "SAO unit test supports up to two virtual boundaries" );

  numPositions = ( int )numRequested;

  if( numRequested == 0 )
  {
    return;
  }

  if( numRequested == 1 )
  {
    switch( placement )
    {
    case SaoVirtualBoundaryCase::NearEdge:
      positions[0] = 1;
      break;
    case SaoVirtualBoundaryCase::BlockStart:
      positions[0] = 0;
      break;
    case SaoVirtualBoundaryCase::BlockEnd:
      positions[0] = ( int )size;
      break;
    default:
      positions[0] = ( int )size / 2;
      break;
    }
  }
  else // numRequested == 2
  {
    switch( placement )
    {
    case SaoVirtualBoundaryCase::NearEdge:
      positions[0] = 1;
      positions[1] = ( int )size - 1;
      break;
    case SaoVirtualBoundaryCase::BlockStart:
      positions[0] = 0;
      positions[1] = 1;
      break;
    case SaoVirtualBoundaryCase::BlockEnd:
      positions[0] = ( int )size - 1;
      positions[1] = ( int )size;
      break;
    default:
      positions[0] = ( int )size / 3;
      positions[1] = ( int )( 2 * size ) / 3;
      break;
    }
  }
}

static constexpr unsigned alignUp( const unsigned value, const unsigned vectorAlign )
{
  return ( value + vectorAlign - 1 ) & ~( vectorAlign - 1 );
}

static bool check_one_offsetBlock( SampleAdaptiveOffset* ref, SampleAdaptiveOffset* opt, int bitDepth, int typeIdx,
                                   unsigned width, unsigned height, const SaoAvailCase& avail,
                                   const SaoVirtualBoundaryCase& vbCase, unsigned caseIdx,
                                   std::ostringstream& sstm_test )
{
  DimensionGenerator rng;
  InputGenerator<Pel> inputGenerator{ ( unsigned )bitDepth, /*is_signed=*/false };
  const ClpRng clpRng{ bitDepth };

  // Padding covers EO neighbor reads and SIMD paths that process a final partial vector.
  static constexpr unsigned padLeft = 1;
  static constexpr unsigned padRight = 16; // Add enough padding on the right for SIMD processing.
  static constexpr unsigned padTop = 1;
  static constexpr unsigned padBottom = 1;
  const unsigned srcStride = padLeft + width + padRight;
  const unsigned srcRows = padTop + height + padBottom;
  static constexpr unsigned vectorAlign = 8;
  const unsigned dstStride = alignUp( width + padRight, vectorAlign );
  const unsigned dstRows = height;

  // Use aligned buffers.
  Pel* src = ( Pel* )xMalloc( Pel, srcRows * srcStride );
  Pel* dstRef = ( Pel* )xMalloc( Pel, dstRows * dstStride );
  Pel* dstOpt = ( Pel* )xMalloc( Pel, dstRows * dstStride );

  std::generate_n( src, srcRows * srcStride, inputGenerator );

  // Point srcBlk inside the padded buffer so EO modes can read neighboring samples.
  const Pel* srcBlk = src + padTop * srcStride + padLeft;

  // Pre-fill dst with source block values to match the real resBlk precondition.
  // EO modes leave boundary/disabled samples unchanged, and those samples are still checked.
  for( unsigned y = 0; y < height; y++ )
  {
    std::copy_n( srcBlk + y * srcStride, width, dstRef + y * dstStride );
    std::copy_n( srcBlk + y * srcStride, width, dstOpt + y * dstStride );
  }

  int offset[MAX_NUM_SAO_CLASSES] = { 0 };
  int startIdx = 0;
  const int maxOffset = SampleAdaptiveOffset::getMaxOffsetQVal( bitDepth );
  if( typeIdx == SAO_TYPE_BO )
  {
    startIdx = rng.get( 0, MAX_NUM_SAO_CLASSES - 1 );
    for( int i = 0; i < 4; i++ )
    {
      // BO uses offsets for 4 consecutive bands starting at startIdx, with wraparound.
      offset[( startIdx + i ) % MAX_NUM_SAO_CLASSES] = rng.get( 0, 2 * maxOffset ) - maxOffset;
    }
  }
  else
  {
    for( int i = 0; i < NUM_SAO_EO_CLASSES; i++ )
    {
      offset[i] = rng.get( 0, 2 * maxOffset ) - maxOffset;
    }
    offset[SAO_CLASS_EO_PLAIN] = 0;
  }

  std::vector<int8_t> signLineBuf1Ref( MAX_CU_SIZE + 2 );
  std::vector<int8_t> signLineBuf2Ref( MAX_CU_SIZE + 2 );
  std::vector<int8_t> signLineBuf1Opt( MAX_CU_SIZE + 2 );
  std::vector<int8_t> signLineBuf2Opt( MAX_CU_SIZE + 2 );

  int horVirBndryPos[2] = { 0, 0 };
  int verVirBndryPos[2] = { 0, 0 };
  int numHorVirBndry = 0;
  int numVerVirBndry = 0;
  fillVirtualBoundaryPositions( horVirBndryPos, numHorVirBndry, height, vbCase.numHorizontal, vbCase.placement );
  fillVirtualBoundaryPositions( verVirBndryPos, numVerVirBndry, width, vbCase.numVertical, vbCase.placement );
  const bool isCtuCrossedByVirtualBoundaries = numHorVirBndry > 0 || numVerVirBndry > 0;

  const bool aboveLeft = avail.above && avail.left;
  const bool aboveRight = avail.above && avail.right;
  const bool belowLeft = avail.below && avail.left;
  const bool belowRight = avail.below && avail.right;

  ref->offsetBlock( bitDepth, clpRng, typeIdx, offset, startIdx, srcBlk, dstRef, srcStride, dstStride, width, height,
                    avail.left, avail.right, avail.above, avail.below, aboveLeft, aboveRight, belowLeft, belowRight,
                    &signLineBuf1Ref, &signLineBuf2Ref, isCtuCrossedByVirtualBoundaries, horVirBndryPos, verVirBndryPos,
                    numHorVirBndry, numVerVirBndry );
  opt->offsetBlock( bitDepth, clpRng, typeIdx, offset, startIdx, srcBlk, dstOpt, srcStride, dstStride, width, height,
                    avail.left, avail.right, avail.above, avail.below, aboveLeft, aboveRight, belowLeft, belowRight,
                    &signLineBuf1Opt, &signLineBuf2Opt, isCtuCrossedByVirtualBoundaries, horVirBndryPos, verVirBndryPos,
                    numHorVirBndry, numVerVirBndry );

  std::ostringstream sstm_subtest;
  sstm_subtest << sstm_test.str() << " avail=" << avail.name << " vb=" << vbCase.name << " case=" << caseIdx;

  const bool passed = compare_values_2d( sstm_subtest.str(), dstRef, dstOpt, height, width, dstStride );

  xFree( src );
  xFree( dstRef );
  xFree( dstOpt );

  return passed;
}

static bool check_offsetBlock( SampleAdaptiveOffset* ref, SampleAdaptiveOffset* opt, unsigned numCases, int bitDepth,
                               int typeIdx, unsigned width, unsigned height )
{
  static constexpr const char* typeNames[] = { "EO_0", "EO_90", "EO_135", "EO_45", "BO" };

  std::ostringstream sstm_test;
  sstm_test << "SampleAdaptiveOffset::offsetBlock bd=" << bitDepth << " typeIdx=" << typeNames[typeIdx]
            << " w=" << width << " h=" << height;
  std::cout << "Testing " << sstm_test.str() << std::endl;

  static constexpr SaoAvailCase availCases[] = {
      { false, false, false, false, "l0_r0_a0_b0"  },
      { false, false, false, true,  "l0_r0_a0_b1"  },
      { false, false, true,  false, "l0_r0_a1_b0"  },
      { false, false, true,  true,  "l0_r0_a1_b1"  },
      { false, true,  false, false, "l0_r1_a0_b0"  },
      { false, true,  false, true,  "l0_r1_a0_b1"  },
      { false, true,  true,  false, "l0_r1_a1_b0"  },
      { false, true,  true,  true,  "l0_r1_a1_b1"  },
      { true,  false, false, false, "l1_r0_a0_b0"  },
      { true,  false, false, true,  "l1_r0_a0_b1"  },
      { true,  false, true,  false, "l1_r0_a1_b0"  },
      { true,  false, true,  true,  "l1_r0_a1_b1"  },
      { true,  true,  false, false, "l1_r1_a0_b0"  },
      { true,  true,  false, true,  "l1_r1_a0_b1"  },
      { true,  true,  true,  false, "l1_r1_a1_b0"  },
      { true,  true,  true,  true,  "allAvailCase" },
  };
  static constexpr SaoVirtualBoundaryCase vbCases[] = {
      { 0, 0, SaoVirtualBoundaryCase::Middle,     "none"            },
      { 1, 0, SaoVirtualBoundaryCase::Middle,     "vertical"        },
      { 0, 1, SaoVirtualBoundaryCase::Middle,     "horizontal"      },
      { 1, 1, SaoVirtualBoundaryCase::Middle,     "both"            },
      { 1, 1, SaoVirtualBoundaryCase::NearEdge,   "bothNearEdge"    },
      { 1, 1, SaoVirtualBoundaryCase::BlockStart, "bothBlockStart"  },
      { 1, 1, SaoVirtualBoundaryCase::BlockEnd,   "bothBlockEnd"    },
      { 2, 0, SaoVirtualBoundaryCase::Middle,     "twoVertical"     },
      { 0, 2, SaoVirtualBoundaryCase::Middle,     "twoHorizontal"   },
      { 2, 2, SaoVirtualBoundaryCase::Middle,     "twoEach"         },
      { 2, 2, SaoVirtualBoundaryCase::NearEdge,   "twoEachNearEdge" },
  };

  bool passed = true;
  constexpr unsigned allAvailCaseIdx = sizeof( availCases ) / sizeof( availCases[0] ) - 1;
  const unsigned numAvailCases = typeIdx == SAO_TYPE_BO ? 1 : sizeof( availCases ) / sizeof( availCases[0] );
  constexpr unsigned numVbCases = sizeof( vbCases ) / sizeof( vbCases[0] );
  const unsigned numTestCases = std::max( numCases, numAvailCases * numVbCases );

  for( unsigned caseIdx = 0; caseIdx < numTestCases; caseIdx++ )
  {
    const SaoAvailCase& avail =
        typeIdx == SAO_TYPE_BO ? availCases[allAvailCaseIdx] : availCases[caseIdx % numAvailCases];
    const SaoVirtualBoundaryCase& vbCase = vbCases[( caseIdx / numAvailCases ) % numVbCases];
    passed = check_one_offsetBlock( ref, opt, bitDepth, typeIdx, width, height, avail, vbCase, caseIdx, sstm_test ) &&
             passed;
  }
  return passed;
}

static bool test_SampleAdaptiveOffset()
{
  SampleAdaptiveOffset ref{ /*enableOpt=*/false };
  SampleAdaptiveOffset opt{ /*enableOpt=*/true };

  unsigned numCases = NUM_CASES;
  bool passed = true;

  for( int bitDepth : { 8, 10 } )
  {
    for( int typeIdx : { SAO_TYPE_EO_0, SAO_TYPE_EO_90, SAO_TYPE_EO_135, SAO_TYPE_EO_45, SAO_TYPE_BO } )
    {
      for( unsigned h : { 8, 16, 32, 48, 64, 128 } )
      {
        for( unsigned w : { 8, 16, 24, 32, 40, 44, 64, 72, 128 } )
        {
          passed = check_offsetBlock( &ref, &opt, numCases, bitDepth, typeIdx, w, h ) && passed;
        }
      }
    }
  }

  return passed;
}
#endif // ENABLE_SIMD_OPT_SAO

#if ENABLE_SIMD_OPT_INTRAPRED
static bool test_MipMatrixMul()
{
  IntraPrediction ref;
  IntraPrediction opt;
#if defined( TARGET_SIMD_X86 )
  opt.initIntraPredictionX86();
#endif
#if defined( TARGET_SIMD_ARM )
  opt.initIntraPredictionARM();
#endif

  DimensionGenerator rng;
  bool passed = true;

  // the three MIP block size classes: inputs, outputs, and whether the first input is left out
  struct MipShape { int inputSize, outputSize; bool skipFirstInput; };
  for( const MipShape shape : { MipShape{ 4, 16, false }, MipShape{ 8, 16, false }, MipShape{ 8, 64, true } } )
  {
    for( int bd : { 8, 10 } )
    {
      for( int c = 0; c < 4 * NUM_CASES; c++ )
      {
        const bool extreme  = c < 4;   // the largest weights with the largest inputs of either sign
        const int  rowLength = shape.inputSize - ( shape.skipFirstInput ? 1 : 0 );

        // exactly the size of a matrix, so that the last row is at the end of the allocation
        std::vector<uint8_t> matrix( shape.outputSize * rowLength );
        for( auto& w : matrix )
        {
          w = extreme ? 127 : (uint8_t) rng.get( 0, 127 );
        }

        // the inputs are differences of samples, the first one as computed in deriveBoundaryData()
        Pel input[MIP_MAX_INPUT_SIZE];
        for( int i = 0; i < MIP_MAX_INPUT_SIZE; i++ )
        {
          const int limit = ( 1 << bd ) - 1;
          input[i] = extreme ? Pel( ( c & 1 ) ? limit : -limit ) : Pel( (int) rng.get( 0, 2 * limit ) - limit );
        }
        int sum = 0;
        for( int i = 0; i < shape.inputSize; i++ )
        {
          sum += input[i];
        }
        const int offset      = ( 1 << ( MIP_SHIFT_MATRIX - 1 ) ) - MIP_OFFSET_MATRIX * sum;
        const int inputOffset = extreme ? ( ( c & 2 ) ? ( 1 << bd ) - 1 : 0 ) : (int) rng.get( 0, ( 1 << bd ) - 1 );

        Pel resultRef[MIP_MAX_REDUCED_OUTPUT_SAMPLES];
        Pel resultOpt[MIP_MAX_REDUCED_OUTPUT_SAMPLES];
        ref.MipMatrixMul( resultRef, input, matrix.data(), shape.inputSize, shape.outputSize, shape.skipFirstInput, offset, inputOffset, bd );
        opt.MipMatrixMul( resultOpt, input, matrix.data(), shape.inputSize, shape.outputSize, shape.skipFirstInput, offset, inputOffset, bd );

        std::ostringstream sstm;
        sstm << "MipMatrixMul inputs=" << shape.inputSize << " outputs=" << shape.outputSize << " bd=" << bd << " case=" << c;
        passed &= compare_values_2d( sstm.str(), resultRef, resultOpt, 1, (unsigned) shape.outputSize );
      }
    }
  }
  return passed;
}

static bool test_MipUpsampleHor()
{
  IntraPrediction ref;
  IntraPrediction opt;
#if defined( TARGET_SIMD_X86 )
  opt.initIntraPredictionX86();
#endif
#if defined( TARGET_SIMD_ARM )
  opt.initIntraPredictionARM();
#endif

  DimensionGenerator rng;
  bool passed = true;

  for( unsigned bd : { 8u, 10u } )
  {
    for( int reducedSize : { 4, 8 } )
    {
      for( int upsmpFactor : { 2, 4, 8, 16 } )
      {
        if( reducedSize * upsmpFactor > 64 )
        {
          continue;   // MIP blocks are at most 64 wide
        }
        // the boundary step is the vertical upsampling factor
        for( int bndryStep : { 1, 2, 4, 8 } )
        {
          for( int c = 0; c < NUM_CASES; c++ )
          {
            InputGenerator<Pel> g{ bd, /*is_signed=*/false };
            std::vector<Pel> src( reducedSize * reducedSize );
            std::vector<Pel> bndry( reducedSize * bndryStep );
            std::generate( src.begin(), src.end(), g );
            std::generate( bndry.begin(), bndry.end(), g );

            // The rows are compared including the stride padding, so writes outside them are detected.
            const int       width     = reducedSize * upsmpFactor;
            const ptrdiff_t dstStride = width + rng.get( 0, 8 );
            std::vector<Pel> dstRef( dstStride * reducedSize, 0 );
            std::vector<Pel> dstOpt( dstStride * reducedSize, 0 );

            ref.MipUpsampleHor( dstRef.data(), dstStride, src.data(), bndry.data(), bndryStep, reducedSize, upsmpFactor );
            opt.MipUpsampleHor( dstOpt.data(), dstStride, src.data(), bndry.data(), bndryStep, reducedSize, upsmpFactor );

            std::ostringstream sstm;
            sstm << "MipUpsampleHor bd=" << bd << " reduced=" << reducedSize << " factor=" << upsmpFactor << " bndryStep=" << bndryStep;
            passed &= compare_values_2d( sstm.str(), dstRef.data(), dstOpt.data(), (unsigned) reducedSize, (unsigned) dstStride, (unsigned) dstStride );
          }
        }
      }
    }
  }
  return passed;
}
#endif // ENABLE_SIMD_OPT_INTRAPRED

#if ENABLE_SIMD_OPT_QUANT
template<typename T>
bool test_DeQuant_impl( const Quant& ref, const Quant& opt, int w, int h, int srcStride )
{
  static_assert( std::is_same<T, TCoeffSig>::value || std::is_same<T, TCoeff>::value, "wrong coeff type" );

  DimensionGenerator rng;

  std::vector<T> src( srcStride * h + 8 );   // +8 to prevent SIMD out-of-bounds read
  std::generate( src.begin(), src.end(), InputGenerator<T>( 14 ) );

  const int maxX = rng.get( 0, w - 1 );
  const int maxY = rng.get( 0, h - 1 );

  const int rightShift = rng.get( 0, 20 ) - 10;

  const uint32_t maxLog2TrDynamicRange = 15;
  const int      scaleBits             = ( IQUANT_SHIFT + 1 );
  const uint32_t targetInputBitDepth   = std::min<uint32_t>( maxLog2TrDynamicRange + 1, 32 + rightShift - scaleBits );

  const int    inputMaximum     = ( 1 << ( targetInputBitDepth - 1 ) ) - 1;
  const TCoeff transformMaximum = ( 1 << maxLog2TrDynamicRange ) - 1;

  const int scaleQP = rng.getOneOf<int>( { 40, 45, 51, 57, 64, 72, 80, 90, 102 } );

  std::vector<TCoeff> dst_ref( MAX_CU_SIZE * MAX_CU_SIZE, 0 );
  std::vector<TCoeff> dst_opt( MAX_CU_SIZE * MAX_CU_SIZE, 0 );

  bool passed = true;
  {
    std::ostringstream sstm;

    if ( std::is_same<T, TCoeffSig>::value )
    {
      // cast to TCoeffSig is only needed to ensure compilation, although this branch is never taken, when it has type TCoeff
      ref.DeQuant( w, maxX, maxY, scaleQP, (const TCoeffSig*) src.data(), srcStride, dst_ref.data(), rightShift, inputMaximum, transformMaximum );
      opt.DeQuant( w, maxX, maxY, scaleQP, (const TCoeffSig*) src.data(), srcStride, dst_opt.data(), rightShift, inputMaximum, transformMaximum );
      sstm << "DeQuant";
    }
    else   // T = TCoeff
    {
      // cast to TCoeff is only needed to ensure compilation, although this branch is never taken, when it has type TCoeffSig
      ref.DeQuantPCM( w, maxX, maxY, scaleQP, (const TCoeff*) src.data(), srcStride, dst_ref.data(), rightShift, inputMaximum, transformMaximum );
      opt.DeQuantPCM( w, maxX, maxY, scaleQP, (const TCoeff*) src.data(), srcStride, dst_opt.data(), rightShift, inputMaximum, transformMaximum );
      sstm << "DeQuantPCM";
    }

    sstm << " w=" << w << " h=" << h << " stride=" << srcStride << " maxX=" << maxX << " maxY=" << maxY << " scaleQP=" << scaleQP << " rightShift=" << rightShift
         << " inputMaximum=" << inputMaximum << " transformMaximum=" << transformMaximum;
    passed &= compare_values_2d( sstm.str(), dst_ref.data(), dst_opt.data(), h, w, srcStride );
  }

  {
    std::vector<int> dequantCoef( w * h + 4 );   // +4 to prevent SIMD out-of-bounds read
    std::generate( dequantCoef.begin(), dequantCoef.end(), InputGenerator<int>( 8, false ) );

    std::ostringstream sstm;
    if ( std::is_same<T, TCoeffSig>::value )
    {
      // cast to TCoeffSig is only needed to ensure compilation, although this branch is never taken, when it has type TCoeff
      ref.DeQuantScaling( w, maxX, maxY, scaleQP, dequantCoef.data(), (const TCoeffSig*) src.data(), srcStride, dst_ref.data(), rightShift, inputMaximum, transformMaximum );
      opt.DeQuantScaling( w, maxX, maxY, scaleQP, dequantCoef.data(), (const TCoeffSig*) src.data(), srcStride, dst_opt.data(), rightShift, inputMaximum, transformMaximum );
      sstm << "DeQuantScaling";
    }
    else   // T = TCoeff
    {
      // cast to TCoeff is only needed to ensure compilation, although this branch is never taken, when it has type TCoeffSig
      ref.DeQuantScalingPCM( w, maxX, maxY, scaleQP, dequantCoef.data(), (const TCoeff*) src.data(), srcStride, dst_ref.data(), rightShift, inputMaximum, transformMaximum );
      opt.DeQuantScalingPCM( w, maxX, maxY, scaleQP, dequantCoef.data(), (const TCoeff*) src.data(), srcStride, dst_opt.data(), rightShift, inputMaximum, transformMaximum );
      sstm << "DeQuantScalingPCM";
    }

    sstm << " w=" << w << " h=" << h << " stride=" << srcStride << " maxX=" << maxX << " maxY=" << maxY << " scaleQP=" << scaleQP
         << " rightShift=" << rightShift << " inputMaximum=" << inputMaximum << " transformMaximum=" << transformMaximum;
    passed &= compare_values_2d( sstm.str(), dst_ref.data(), dst_opt.data(), h, w, srcStride );
  }
  return passed;
}

static bool test_DeQuant()
{
  Quant ref{ nullptr, /*enableOpt=*/false };
  Quant opt{ &ref,    /*enableOpt=*/true };

  bool passed = true;
  for( unsigned w: { 1, 2, 4, 8, 16, 32, 64 } )
  {
    for( unsigned h: { 1, 2, 4, 8, 16, 32, 64 } )
    {
      for( unsigned stride: { w, w + 2, w + 4, w + 8, 128u } )
      {
        for( int i=0; i<NUM_CASES; ++i )
        {
          passed &= test_DeQuant_impl<TCoeffSig>( ref, opt, w, h, stride );
          passed &= test_DeQuant_impl<TCoeff>   ( ref, opt, w, h, stride );
        }
      }
    }
  }

  return passed;
}
#endif // ENABLE_SIMD_OPT_QUANT

#if ENABLE_SIMD_OPT_INTRAPRED
static bool test_CiipBlend()
{
  IntraPrediction ref;
  IntraPrediction opt;
#if defined( TARGET_SIMD_X86 )
  opt.initIntraPredictionX86();
#endif
#if defined( TARGET_SIMD_ARM )
  opt.initIntraPredictionARM();
#endif

  DimensionGenerator rng;
  bool passed = true;

  for( unsigned bd : { 8u, 10u } )
  {
    for( bool maxInput : { false, true } )
    {
      for( int width : { 4, 8, 12, 16, 20, 24, 32, 64 } )
      {
        for( int height : { 4, 8, 16, 32, 64 } )
        {
          // the weights depend on whether the left and the above neighbour are intra coded
          for( int wIntra : { 1, 2, 3 } )
          {
            const int wMerge = 4 - wIntra;

            const ptrdiff_t intraStride = width + rng.get( 0, 8 );
            const ptrdiff_t dstStride   = width + rng.get( 0, 8 );
            std::vector<Pel> intraPred( intraStride * height );
            std::vector<Pel> dstRef( dstStride * height );
            InputGenerator<Pel> g{ bd, /*is_signed=*/false };
            if( maxInput )
            {
              std::fill( intraPred.begin(), intraPred.end(), Pel( ( 1 << bd ) - 1 ) );
              std::fill( dstRef.begin(), dstRef.end(), Pel( ( 1 << bd ) - 1 ) );
            }
            else
            {
              std::generate( intraPred.begin(), intraPred.end(), g );
              std::generate( dstRef.begin(), dstRef.end(), g );
            }
            std::vector<Pel> dstOpt = dstRef;

            ref.CiipBlend( dstRef.data(), dstStride, intraPred.data(), intraStride, width, height, wMerge, wIntra );
            opt.CiipBlend( dstOpt.data(), dstStride, intraPred.data(), intraStride, width, height, wMerge, wIntra );

            // The rows are compared including the stride padding, so writes outside the block are detected.
            std::ostringstream sstm;
            sstm << "CiipBlend bd=" << bd << " w=" << width << " h=" << height << " wIntra=" << wIntra << " max=" << maxInput;
            passed &= compare_values_2d( sstm.str(), dstRef.data(), dstOpt.data(), (unsigned)height, (unsigned)dstStride,
                                         (unsigned)dstStride );
          }
        }
      }
    }
  }
  return passed;
}
#endif // ENABLE_SIMD_OPT_INTRAPRED

#if ENABLE_SIMD_OPT_INTRAPRED
static bool test_IntraPredAngleChroma()
{
  IntraPrediction ref;
  IntraPrediction opt;
#if defined( TARGET_SIMD_X86 )
  opt.initIntraPredictionX86();
#endif
#if defined( TARGET_SIMD_ARM )
  opt.initIntraPredictionARM();
#endif

  DimensionGenerator rng;
  bool passed = true;

  for( unsigned bd : { 8u, 10u } )
  {
    for( unsigned width : { 4u, 8u, 16u, 32u } )
    {
      for( unsigned height : { 2u, 4u, 8u, 16u, 32u } )
      {
        for( int c = 0; c < NUM_CASES; ++c )
        {
          // Size the border buffer for the worst-case deltaInt drift over all rows, plus a
          // margin so a SIMD kernel's vector load past the block width stays in bounds.
          const int MAX_ANGLE     = 32;
          const int SIMD_MARGIN   = 64;
          const int deltaInt_max  = ( MAX_ANGLE * (int)height + 31 ) / 32 + 1;
          const int PAD           = deltaInt_max + SIMD_MARGIN;
          const int RIGHT_MARGIN  = (int)width + deltaInt_max + SIMD_MARGIN;
          const int BORDER_SIZE   = PAD + RIGHT_MARGIN;

          std::vector<int16_t> border( BORDER_SIZE );
          InputGenerator<int16_t> g{ bd, /*is_signed=*/false };
          std::generate( border.begin(), border.end(), g );
          int16_t* pBorder = border.data() + PAD;

          const ptrdiff_t dstStride = (ptrdiff_t)width + rng.get( 0, 8 );
          std::vector<int16_t> dstRef( (size_t)dstStride * height + 16, 0 );
          std::vector<int16_t> dstOpt( (size_t)dstStride * height + 16, 0 );

          const int intraPredAngle = rng.getOneOf<int>( { 32, 16, 6, 3, 1, -1, -3, -6, -16, -32 } );
          const int deltaPos       = intraPredAngle;

          ref.IntraPredAngleChroma8( dstRef.data(), dstStride, pBorder, (int)width, (int)height, deltaPos, intraPredAngle );

          if( width >= 8 )
            opt.IntraPredAngleChroma8( dstOpt.data(), dstStride, pBorder, (int)width, (int)height, deltaPos, intraPredAngle );
          else
            opt.IntraPredAngleChroma4( dstOpt.data(), dstStride, pBorder, (int)width, (int)height, deltaPos, intraPredAngle );

          std::ostringstream sstm;
          sstm << "IntraPredAngleChroma bd=" << bd << " w=" << width << " h=" << height
               << " angle=" << intraPredAngle << " deltaPos=" << deltaPos;
          passed &= compare_values_2d( sstm.str(), dstRef.data(), dstOpt.data(),
                                       height, width, (unsigned)dstStride );
        }
      }
    }
  }
  return passed;
}

static bool test_IntraPredAngleCore()
{
  IntraPrediction ref;
  IntraPrediction opt;
#if defined( TARGET_SIMD_X86 )
  opt.initIntraPredictionX86();
#endif
#if defined( TARGET_SIMD_ARM )
  opt.initIntraPredictionARM();
#endif

  DimensionGenerator rng;
  bool passed = true;

  // reconstruct g_intraGaussFilter; it has internal linkage in IntraPrediction.cpp
  TFilterCoeff gaussFilter[32 * 4];
  for( int phase = 0; phase < 32; phase++ )
  {
    const int k = phase >> 1;
    gaussFilter[phase * 4 + 0] = (TFilterCoeff)( 16 - k );
    gaussFilter[phase * 4 + 1] = (TFilterCoeff)( 32 - k );
    gaussFilter[phase * 4 + 2] = (TFilterCoeff)( 16 + k );
    gaussFilter[phase * 4 + 3] = (TFilterCoeff)k;
  }

  // angTable magnitudes routed to IntraPredAngleCore4/8 by xPredIntraAng();
  // multiples of 32 take the plain integer-sample copy path instead
  const std::vector<int> angles = { 1,  2,  3,  4,  6,  8,  10, 12, 14, 16, 18, 20,
                                    23, 26, 29, 35, 39, 45, 51, 57, 73, 86, 102, 171, 341 };

  for( unsigned bd : { 8u, 10u } )
  {
    const ClpRng clpRng{ (int)bd };
    const Pel    maxVal = ( 1 << bd ) - 1;

    for( unsigned width : { 4u, 8u, 16u, 32u, 64u } )
    {
      for( unsigned height : { 2u, 4u, 8u, 16u, 32u, 64u } )
      {
        for( bool useCubicFilter : { true, false } )
        {
          const TFilterCoeff* ff = useCubicFilter ? InterpolationFilter::getChromaFilterTable( 0 ) : gaussFilter;

          for( int c = 0; c < NUM_CASES; c++ )
          {
            // cases 0/1 exercise the cubic filter's upper/lower clamp at phase 16 (-4,36,36,-4)
            const bool forceClipHigh = ( c == 0 );
            const bool forceClipLow  = ( c == 1 );

            const int sign          = rng.getBool() ? 1 : -1;
            const int intraPredAngle = ( forceClipHigh || forceClipLow ) ? 16 : sign * rng.getOneOf( angles );
            const int multiRefIdx    = ( forceClipHigh || forceClipLow ) ? 0 : (int)rng.get( 0, 3 );
            const int deltaPos       = intraPredAngle * ( 1 + multiRefIdx );

            // deltaInt is monotone in deltaPos, so its extremes are at the first/last row
            const int deltaPosEnd = deltaPos + (int)( height - 1 ) * intraPredAngle;
            const int deltaIntLo  = std::min( deltaPos, deltaPosEnd ) >> 5;
            const int deltaIntHi  = std::max( deltaPos, deltaPosEnd ) >> 5;

            const int leftPad     = std::max( 0, -deltaIntLo );
            const int rightLen    = std::max( 0, deltaIntHi ) + (int)width + 3;
            const int SIMD_MARGIN = 16;

            std::vector<Pel> refs( leftPad + rightLen + SIMD_MARGIN );
            InputGenerator<Pel> g{ bd, /*is_signed=*/false };
            std::generate( refs.begin(), refs.end(), g );

            if( forceClipHigh || forceClipLow )
            {
              // row 0, x=0 uses taps {0,max,max,0} or {max,0,0,max}
              for( size_t i = 0; i < refs.size(); i++ )
              {
                const int pos = ( (int)i - leftPad ) & 3;
                const bool isOuterTap = ( pos == 0 || pos == 3 );
                refs[i] = forceClipHigh ? ( isOuterTap ? (Pel)0 : maxVal ) : ( isOuterTap ? maxVal : (Pel)0 );
              }
            }

            Pel* refMain = refs.data() + leftPad;

            const ptrdiff_t dstStride = (ptrdiff_t)width + rng.get( 0, 8 );
            std::vector<Pel> dstRef( (size_t)dstStride * height, -1 );
            std::vector<Pel> dstOpt( (size_t)dstStride * height, -1 );

            // same Core4/Core8 selection as xPredIntraAng() for widths that are multiples of 4
            if( ( width & 7 ) == 0 )
            {
              ref.IntraPredAngleCore8( dstRef.data(), dstStride, refMain, (int)width, (int)height, deltaPos, intraPredAngle, ff, useCubicFilter, clpRng );
              opt.IntraPredAngleCore8( dstOpt.data(), dstStride, refMain, (int)width, (int)height, deltaPos, intraPredAngle, ff, useCubicFilter, clpRng );
            }
            else
            {
              CHECK( ( width & 3 ) != 0, "test width must be a multiple of 4" );
              ref.IntraPredAngleCore4( dstRef.data(), dstStride, refMain, (int)width, (int)height, deltaPos, intraPredAngle, ff, useCubicFilter, clpRng );
              opt.IntraPredAngleCore4( dstOpt.data(), dstStride, refMain, (int)width, (int)height, deltaPos, intraPredAngle, ff, useCubicFilter, clpRng );
            }

            std::ostringstream sstm;
            sstm << "IntraPredAngleCore bd=" << bd << " w=" << width << " h=" << height
                 << " cubic=" << useCubicFilter << " angle=" << intraPredAngle << " deltaPos=" << deltaPos;
            // include the row padding to catch a stray store past width
            passed &= compare_values_2d( sstm.str(), dstRef.data(), dstOpt.data(),
                                         height, (unsigned)dstStride, (unsigned)dstStride );
          }
        }
      }
    }
  }
  return passed;
}

static bool test_IntraPredAngPdpc()
{
  IntraPrediction ref;
  IntraPrediction opt;
#if defined( TARGET_SIMD_X86 )
  opt.initIntraPredictionX86();
#endif
#if defined( TARGET_SIMD_ARM )
  opt.initIntraPredictionARM();
#endif

  DimensionGenerator rng;
  bool passed = true;

  // the inverse angles of the positive angles, as in xPredIntraAng()
  static const int invAngles[] = { 16384, 8192, 5461, 4096, 2731, 2048, 1638, 1365, 1170, 1024, 910, 819, 712, 630, 565,
                                   512, 468, 420, 364, 321, 287, 256, 224, 191, 161, 128, 96, 64, 48, 32, 16 };

  for( unsigned bd : { 8u, 10u } )
  {
    for( int invAngle : invAngles )
    {
      for( int sideSize : { 4, 8, 16, 32, 64 } )
      {
        const int angularScale = std::min( 2, getLog2( sideSize ) - ( getLog2( 3 * invAngle - 2 ) - 8 ) );
        if( angularScale < 0 )
        {
          continue;   // no PDPC for this angle and size
        }

        for( int width : { 1, 2, 4, 8, 16, 32, 64 } )
        {
          for( int height : { 1, 4, 16, 64 } )
          {
            InputGenerator<Pel> g{ bd, /*is_signed=*/false };
            std::vector<Pel> refSide( 256 );
            std::generate( refSide.begin(), refSide.end(), g );

            // The rows are compared including the stride padding, so writes outside the block are detected.
            const ptrdiff_t dstStride = width + rng.get( 0, 8 );
            std::vector<Pel> dstRef( dstStride * height );
            std::generate( dstRef.begin(), dstRef.end(), g );
            std::vector<Pel> dstOpt = dstRef;

            ref.IntraPredAngPdpc( dstRef.data(), dstStride, refSide.data(), width, height, invAngle, angularScale );
            opt.IntraPredAngPdpc( dstOpt.data(), dstStride, refSide.data(), width, height, invAngle, angularScale );

            std::ostringstream sstm;
            sstm << "IntraPredAngPdpc bd=" << bd << " invAngle=" << invAngle << " scale=" << angularScale << " w=" << width << " h=" << height;
            passed &= compare_values_2d( sstm.str(), dstRef.data(), dstOpt.data(), (unsigned) height, (unsigned) dstStride, (unsigned) dstStride );
          }
        }
      }
    }
  }
  return passed;
}

static bool test_IntraPredHorVerPdpc()
{
  IntraPrediction ref;
  IntraPrediction opt;
#if defined( TARGET_SIMD_X86 )
  opt.initIntraPredictionX86();
#endif
#if defined( TARGET_SIMD_ARM )
  opt.initIntraPredictionARM();
#endif

  DimensionGenerator rng;
  bool passed = true;

  for( unsigned bd : { 8u, 10u } )
  {
    const ClpRng clpRng{ ( int ) bd };
    const Pel    maxVal = ( 1 << bd ) - 1;

    for( int width : { 4, 8, 16, 32, 64 } )
    {
      for( int height : { 4, 8, 16, 32, 64 } )
      {
        for( int scale = 0; scale <= 3; scale++ )
        {
          for( int c = 0; c < NUM_CASES; ++c )
          {
            // refMain and refSide point at the sample before the block, as in xPredIntraAng()
            std::vector<Pel> refMain( width + 1 ), refSide( height + 1 );
            InputGenerator<Pel> g{ bd, /*is_signed=*/false };
            std::generate( refMain.begin(), refMain.end(), g );
            std::generate( refSide.begin(), refSide.end(), g );
            Pel topLeft = g();

            // extreme differences between the left and the top-left sample test the clipping
            if( c == 1 )
            {
              std::fill( refSide.begin(), refSide.end(), maxVal );
              topLeft = 0;
            }
            else if( c == 2 )
            {
              std::fill( refSide.begin(), refSide.end(), 0 );
              topLeft = maxVal;
            }

            const ptrdiff_t dstStride = width + rng.get( 0, 8 );
            // the guard values after each block row must stay untouched
            std::vector<Pel> dstRef( dstStride * height, -1 );
            std::vector<Pel> dstOpt( dstStride * height, -1 );

            ref.IntraPredHorVerPdpc( dstRef.data(), dstStride, refMain.data(), refSide.data(), width, height, scale, topLeft, clpRng );
            opt.IntraPredHorVerPdpc( dstOpt.data(), dstStride, refMain.data(), refSide.data(), width, height, scale, topLeft, clpRng );

            std::ostringstream sstm;
            sstm << "IntraPredHorVerPdpc bd=" << bd << " w=" << width << " h=" << height << " scale=" << scale
                 << " case=" << c;
            passed &= compare_values_2d( sstm.str(), dstRef.data(), dstOpt.data(), ( unsigned ) height, ( unsigned ) dstStride, ( unsigned ) dstStride );
          }
        }
      }
    }
  }
  return passed;
}

static bool test_IntraPredPlanar()
{
  IntraPrediction ref;
  IntraPrediction opt;
#if defined( TARGET_SIMD_X86 )
  opt.initIntraPredictionX86();
#endif
#if defined( TARGET_SIMD_ARM )
  opt.initIntraPredictionARM();
#endif

  DimensionGenerator rng;
  const SPS          sps;
  bool               passed = true;

  for( unsigned bd : { 8u, 10u } )
  {
    const Pel maxVal = ( 1 << bd ) - 1;

    // ISP partitions can be 1 or 2 samples wide or high
    for( int width : { 1, 2, 4, 8, 16, 32, 64 } )
    {
      for( int height : { 1, 2, 4, 8, 16, 32, 64 } )
      {
        for( int c = 0; c < NUM_CASES; ++c )
        {
          // the reference samples: the top row (with the top-left and top-right samples) in row 0, the left column
          // (with the bottom-left sample) in column 0, as IntraPrediction::initIntraPatternChType() prepares them;
          // the margin lets SIMD loads read past the top-right sample
          const ptrdiff_t   srcStride = width + 2 + 16;
          std::vector<Pel>  src( srcStride * ( height + 2 ) );
          InputGenerator<Pel> g{ bd, /*is_signed=*/false };
          std::generate( src.begin(), src.end(), g );

          // all samples at the maximum value give the largest sums
          if( c == 1 )
          {
            std::fill( src.begin(), src.end(), maxVal );
          }

          const CPelBuf srcBuf( src.data(), srcStride, width + 2, height + 2 );

          const ptrdiff_t  dstStride = width + rng.get( 0, 8 );
          // the guard values after each block row must stay untouched
          std::vector<Pel> dstRef( dstStride * height, -1 );
          std::vector<Pel> dstOpt( dstStride * height, -1 );
          PelBuf           dstBufRef( dstRef.data(), dstStride, width, height );
          PelBuf           dstBufOpt( dstOpt.data(), dstStride, width, height );

          ref.xPredIntraPlanar( srcBuf, dstBufRef, sps );
          opt.xPredIntraPlanar( srcBuf, dstBufOpt, sps );

          std::ostringstream sstm;
          sstm << "xPredIntraPlanar bd=" << bd << " w=" << width << " h=" << height << " case=" << c;
          passed &= compare_values_2d( sstm.str(), dstRef.data(), dstOpt.data(), ( unsigned ) height, ( unsigned ) dstStride,
                                       ( unsigned ) dstStride );
        }
      }
    }
  }
  return passed;
}
#endif // ENABLE_SIMD_OPT_INTRAPRED

#if ENABLE_SIMD_OPT_INTRAPRED
static bool test_GetLumaRecPixel420Collocated()
{
  IntraPrediction ref;
  IntraPrediction opt;
#if defined( TARGET_SIMD_X86 )
  opt.initIntraPredictionX86();
#endif
#if defined( TARGET_SIMD_ARM )
  opt.initIntraPredictionARM();
#endif

  DimensionGenerator rng;
  bool passed = true;

  for( unsigned bd : { 8u, 10u } )
  {
    for( bool maxInput : { false, true } )
    {
      for( int width = 1; width <= 32; width++ )
      {
        for( int height : { 1, 2, 4, 8, 16, 32 } )
        {
          // The luma block is 2 * width x 2 * height samples, with one column on the left and one line above it,
          // which the downsampling reads.
          const ptrdiff_t srcStride = 2 * width + 1 + rng.get( 0, 8 );
          std::vector<Pel> src( srcStride * ( 2 * height + 1 ) );
          InputGenerator<Pel> g{ bd, /*is_signed=*/false };
          if( maxInput )
          {
            std::fill( src.begin(), src.end(), Pel( ( 1 << bd ) - 1 ) );
          }
          else
          {
            std::generate( src.begin(), src.end(), g );
          }
          const Pel* const block = src.data() + srcStride + 1;

          // The rows are compared after the call, so writes into the stride padding are detected.
          const ptrdiff_t dstStride = width + rng.get( 0, 8 );
          std::vector<Pel> dstRef( dstStride * height, 0 );
          std::vector<Pel> dstOpt( dstStride * height, 0 );

          ref.GetLumaRecPixel420Collocated( width, height, block, srcStride, dstRef.data(), dstStride );
          opt.GetLumaRecPixel420Collocated( width, height, block, srcStride, dstOpt.data(), dstStride );

          std::ostringstream sstm;
          sstm << "GetLumaRecPixel420Collocated bd=" << bd << " w=" << width << " h=" << height << " max=" << maxInput;
          passed &= compare_values_2d( sstm.str(), dstRef.data(), dstOpt.data(), (unsigned)height, (unsigned)dstStride,
                                       (unsigned)dstStride );
        }
      }
    }
  }
  return passed;
}

static bool test_GetLumaRecPixel420Left()
{
  IntraPrediction ref;
  IntraPrediction opt;
#if defined( TARGET_SIMD_X86 )
  opt.initIntraPredictionX86();
#endif
#if defined( TARGET_SIMD_ARM )
  opt.initIntraPredictionARM();
#endif

  DimensionGenerator rng;
  bool passed = true;

  for( unsigned bd : { 8u, 10u } )
  {
    for( bool maxInput : { false, true } )
    {
      for( bool collocated : { false, true } )
      {
        for( int height = 1; height <= 64; height++ )
        {
          // Three luma columns left of the block plus its first column, and one line above it, which the collocated
          // filter reads.
          const ptrdiff_t srcStride = 4 + rng.get( 0, 8 );
          std::vector<Pel> src( srcStride * ( 2 * height + 1 ) );
          InputGenerator<Pel> g{ bd, /*is_signed=*/false };
          if( maxInput )
          {
            std::fill( src.begin(), src.end(), Pel( ( 1 << bd ) - 1 ) );
          }
          else
          {
            std::generate( src.begin(), src.end(), g );
          }
          const Pel* const block = src.data() + srcStride + 3;

          // a column of outputs; the samples between them are compared too
          const ptrdiff_t dstStride = 1 + rng.get( 0, 8 );
          std::vector<Pel> dstRef( dstStride * height, 0 );
          std::vector<Pel> dstOpt( dstStride * height, 0 );

          ref.GetLumaRecPixel420Left( height, block, srcStride, dstRef.data(), dstStride, collocated );
          opt.GetLumaRecPixel420Left( height, block, srcStride, dstOpt.data(), dstStride, collocated );

          std::ostringstream sstm;
          sstm << "GetLumaRecPixel420Left bd=" << bd << " h=" << height << " collocated=" << collocated << " max=" << maxInput;
          passed &= compare_values_2d( sstm.str(), dstRef.data(), dstOpt.data(), (unsigned) height, (unsigned) dstStride,
                                       (unsigned) dstStride );
        }
      }
    }
  }
  return passed;
}
#endif // ENABLE_SIMD_OPT_INTRAPRED

#if ENABLE_SIMD_OPT && ( defined( TARGET_SIMD_X86 ) || defined( TARGET_SIMD_ARM ) )
// Adds film grain to a few rows of a random picture with the scalar FilmGrainImpl and with a SIMD one, both set up
// alike, the way FilmGrain::add_grain_line does it, and compares all three planes.
template<typename Pel>
static bool check_one_FilmGrainImpl( FilmGrainImpl* ref, FilmGrainImpl* opt, const std::string& simdName,
                                     unsigned bitDepth, int subx, int suby )
{
  DimensionGenerator rng;

  // Pattern samples are clipped to [-127, 127] when the decoder generates them.
  std::vector<int8_t> lumaPattern( 64 * 64 ), chromaPattern( 64 * 64 );

  // Every component gets every scaling factor 0..255: an odd step makes the LUT a permutation of 0..255.
  uint8_t scaleLut[3][256];
  uint8_t patternLut[3][256];
  bool    allZero[3];
  for( int c = 0; c < 3; c++ )
  {
    const unsigned start = rng.get( 0, 255 );
    const unsigned step  = 2 * rng.get( 0, 127 ) + 1;
    allZero[c]           = rng.getBool();
    for( unsigned k = 0; k < 256; k++ )
    {
      scaleLut[c][k]   = ( start + step * k ) & 255;
      patternLut[c][k] = allZero[c] ? 0 : rng.get( 0, VFGS_MAX_PATTERNS - 1 ) << 4;
    }
  }

  // FilmGrain::init_sei passes log2_scale_factor (minus one for the auto-regressive model), always 2..7.
  const int scaleShift = rng.get( 2, 7 );

  for( FilmGrainImpl* impl : { ref, opt } )
  {
    impl->set_depth( bitDepth );
    impl->set_chroma_subsampling( subx, suby );
    impl->set_scale_shift( scaleShift );
  }
  for( int i = 0; i < VFGS_MAX_PATTERNS; i++ )
  {
    const auto patternSample = [&]() { return int8_t( int( rng.get( 0, 254 ) ) - 127 ); };
    std::generate( lumaPattern.begin(), lumaPattern.end(), patternSample );
    std::generate( chromaPattern.begin(), chromaPattern.end(), patternSample );
    for( FilmGrainImpl* impl : { ref, opt } )
    {
      impl->set_luma_pattern( i, lumaPattern.data() );
      impl->set_chroma_pattern( i, chromaPattern.data() );
    }
  }
  for( int c = 0; c < 3; c++ )
  {
    for( FilmGrainImpl* impl : { ref, opt } )
    {
      impl->set_scale_lut( c, scaleLut[c] );
      impl->set_pattern_lut( c, patternLut[c], allZero[c] );
    }
  }

  // add_grain_block needs a width above 128; VVC picture widths are multiples of 8. 40 rows cover the overlap
  // rows 16, 17, 32 and 33. The last 16-sample block of a row may read and write up to 8 samples past the width.
  const int width        = rng.get( 136, 520, 8 );
  const int height       = 40;
  const int lumaStride   = width + 16;
  const int chromaStride = width / subx + 16;
  const int chromaHeight = height / suby;

  InputGenerator<Pel> g{ bitDepth, /*is_signed=*/false };
  std::vector<Pel>    planeRef[3];
  planeRef[0].resize( lumaStride * height );
  planeRef[1].resize( chromaStride * chromaHeight );
  planeRef[2].resize( chromaStride * chromaHeight );
  for( auto& plane : planeRef )
  {
    std::generate( plane.begin(), plane.end(), g );
  }
  std::vector<Pel> planeOpt[3] = { planeRef[0], planeRef[1], planeRef[2] };

  // One random seed per 16-row block line, as FilmGrain::prepareBlockSeeds makes them. The block offsets and signs
  // come from all 32 bits, but rand() may give only 15.
  std::vector<uint32_t> lineSeeds( height / 16 + 2 );
  std::generate( lineSeeds.begin(), lineSeeds.end(),
                 []() { return uint32_t( rand() ) << 30 ^ uint32_t( rand() ) << 15 ^ uint32_t( rand() ); } );

  int16_t grainRef[3][32] = {}, grainOpt[3][32] = {};
  uint8_t scaleRef[3][32] = {}, scaleOpt[3][32] = {};

  for( int y = 0; y < height; y++ )
  {
    uint32_t rnd    = lineSeeds[y / 16 + 1];
    uint32_t rnd_up = lineSeeds[y / 16];
    for( int x = 0; x < width; x += 16 )
    {
      for( int c = 0; c < 3; c++ )
      {
        const int rowOffset = c ? chromaStride * ( y / suby ) : lumaStride * y;
        ref->add_grain_block( planeRef[c].data() + rowOffset, c, x, y, width, rnd, rnd_up, grainRef, scaleRef );
        opt->add_grain_block( planeOpt[c].data() + rowOffset, c, x, y, width, rnd, rnd_up, grainOpt, scaleOpt );
      }
      rnd    = prng( rnd );
      rnd_up = prng( rnd_up );
    }
  }

  std::ostringstream sstm;
  sstm << "FilmGrainImpl " << simdName << " bitDepth=" << bitDepth << " subx=" << subx << " suby=" << suby
       << " scaleShift=" << scaleShift << " width=" << width << " allZero=" << allZero[0] << allZero[1] << allZero[2];

  bool passed = true;
  passed = compare_values_2d( sstm.str() + " Y", planeRef[0].data(), planeOpt[0].data(), height, lumaStride ) && passed;
  passed = compare_values_2d( sstm.str() + " U", planeRef[1].data(), planeOpt[1].data(), chromaHeight, chromaStride ) && passed;
  passed = compare_values_2d( sstm.str() + " V", planeRef[2].data(), planeOpt[2].data(), chromaHeight, chromaStride ) && passed;
  return passed;
}

static bool test_FilmGrainImpl()
{
  // Every SIMD implementation the CPU runs is tested: the x86 SSE4.1 and AVX2 code paths differ, and ARM builds have
  // the x86 code (through SIMD Everywhere) besides the Neon code.
  std::vector<std::pair<std::string, std::unique_ptr<FilmGrainImpl>>> optImpls;
#if defined( TARGET_SIMD_X86 )
  const X86_VEXT vext = read_x86_extension_flags();
  if( vext >= SSE41 )
  {
    optImpls.emplace_back( "SSE41", std::make_unique<FilmGrainImplX86<SSE41>>() );
  }
#  if ENABLE_AVX2_IMPLEMENTATIONS
  if( vext >= AVX2 )
  {
    optImpls.emplace_back( "AVX2", std::make_unique<FilmGrainImplX86<AVX2>>() );
  }
#  endif
#endif
#if defined( TARGET_SIMD_ARM )
  if( read_arm_extension_flags() >= arm_simd::NEON )
  {
    optImpls.emplace_back( "NEON", std::make_unique<FilmGrainImplARM<arm_simd::NEON>>() );
  }
#endif

  bool passed = true;
  for( auto& optImpl : optImpls )
  {
    printf( "Testing FilmGrainImpl %s\n", optImpl.first.c_str() );
    for( unsigned bitDepth : { 8u, 10u } )
    {
      // 4:2:0, 4:2:2 and 4:4:4, as FilmGrain::setColorFormat sets them
      for( auto subsampling : { std::make_pair( 2, 2 ), std::make_pair( 2, 1 ), std::make_pair( 1, 1 ) } )
      {
        for( int i = 0; i < NUM_CASES; i++ )
        {
          FilmGrainImpl ref;
          if( bitDepth == 8 )
          {
            passed = check_one_FilmGrainImpl<uint8_t>( &ref, optImpl.second.get(), optImpl.first, bitDepth,
                                                       subsampling.first, subsampling.second ) && passed;
          }
          else
          {
            passed = check_one_FilmGrainImpl<uint16_t>( &ref, optImpl.second.get(), optImpl.first, bitDepth,
                                                        subsampling.first, subsampling.second ) && passed;
          }
        }
      }
    }
  }
  return passed;
}
#endif // ENABLE_SIMD_OPT && ( defined( TARGET_SIMD_X86 ) || defined( TARGET_SIMD_ARM ) )

// Overwrites a part of the stack that the next call's locals will occupy, so that a read of an uninitialized local
// gives a different value each time.
#if defined( _MSC_VER )
__declspec( noinline )
#else
__attribute__( ( noinline ) )
#endif
static void overwrite_stack( uint8_t value )
{
  volatile uint8_t area[1 << 16];
  for( size_t i = 0; i < sizeof( area ); i++ )
  {
    area[i] = value;
  }
}

// Adds grain to a flat picture through FilmGrain, as VVDecImpl::xAddGrain does, and returns the three planes.
template<typename Pel>
static std::vector<Pel> add_grain_to_flat_picture( FilmGrain& filmGrain, vvdecColorFormat format, unsigned bitDepth,
                                                   int width, int height, int chromaWidth, int chromaHeight )
{
  std::vector<Pel> picture( width * height + 2 * chromaWidth * chromaHeight, Pel( 1 << ( bitDepth - 1 ) ) );
  Pel*             planeU = picture.data() + width * height;
  Pel*             planeV = planeU + chromaWidth * chromaHeight;

  filmGrain.setDepth( bitDepth );
  filmGrain.setColorFormat( format );
  filmGrain.prepareBlockSeeds( width, height, 0xdeadbeef );
  for( int y = 0; y < height; y++ )
  {
    const int chromaRow = format == VVDEC_CF_YUV420_PLANAR ? y / 2 : y;
    Pel*      rowU      = format == VVDEC_CF_YUV400_PLANAR ? nullptr : planeU + chromaWidth * chromaRow;
    Pel*      rowV      = format == VVDEC_CF_YUV400_PLANAR ? nullptr : planeV + chromaWidth * chromaRow;
    filmGrain.add_grain_line( picture.data() + width * y, rowU, rowV, y, width );
  }
  return picture;
}

struct GrainStatistics
{
  double strength;             // standard deviation of the grain
  double correlationRight;     // correlation of the grain of a sample and of its right neighbour
  double correlationDown;      // the same for the sample below
  int    blocksWithoutGrain;   // blocks of 16x16 luma samples' area without any grain
};

template<typename Pel>
static GrainStatistics grain_statistics( const Pel* plane, int width, int height, int blockWidth, int blockHeight,
                                         Pel flat )
{
  auto grain       = [&]( int x, int y ) { return double( plane[y * width + x] ) - flat; };
  auto correlation = [&]( int dx, int dy )
  {
    double sumA = 0, sumB = 0, sumAA = 0, sumBB = 0, sumAB = 0;
    for( int y = 0; y < height - dy; y++ )
    {
      for( int x = 0; x < width - dx; x++ )
      {
        const double a = grain( x, y ), b = grain( x + dx, y + dy );
        sumA += a;
        sumB += b;
        sumAA += a * a;
        sumBB += b * b;
        sumAB += a * b;
      }
    }
    const double n = double( width - dx ) * ( height - dy );
    return ( sumAB / n - sumA / n * sumB / n )
           / std::sqrt( ( sumAA / n - sumA / n * sumA / n ) * ( sumBB / n - sumB / n * sumB / n ) );
  };

  GrainStatistics stats;
  stats.correlationRight   = correlation( 1, 0 );
  stats.correlationDown    = correlation( 0, 1 );
  stats.blocksWithoutGrain = 0;
  double sum = 0, sumSq = 0;
  for( int by = 0; by < height; by += blockHeight )
  {
    for( int bx = 0; bx < width; bx += blockWidth )
    {
      bool hasGrain = false;
      for( int y = by; y < by + blockHeight; y++ )
      {
        for( int x = bx; x < bx + blockWidth; x++ )
        {
          sum += grain( x, y );
          sumSq += grain( x, y ) * grain( x, y );
          hasGrain |= grain( x, y ) != 0;
        }
      }
      stats.blocksWithoutGrain += !hasGrain;
    }
  }
  const double n = double( width ) * height;
  stats.strength = std::sqrt( sumSq / n - sum / n * sum / n );
  return stats;
}

// Fills an FGC SEI message that gives all three components one intensity interval with the same model values, except
// for the ones of lumaVariant.
static void fill_film_grain_characteristics( vvdecSEIFilmGrainCharacteristics& fgc, int modelId, bool lumaVariant )
{
  fgc.filmGrainModelId                        = modelId;
  fgc.log2ScaleFactor                         = 5;
  fgc.filmGrainCharacteristicsPersistenceFlag = true;
  for( int c = 0; c < 3; c++ )
  {
    vvdecCompModel& compModel                                = fgc.compModel[c];
    compModel.presentFlag                                    = true;
    compModel.numIntensityIntervals                          = 1;
    compModel.intensityValues[0].intensityIntervalLowerBound = 0;
    compModel.intensityValues[0].intensityIntervalUpperBound = 255;
    int* values                                              = compModel.intensityValues[0].compModelValue;
    values[0]                                                = 200;   // scaling factor
    if( modelId == 0 )
    {
      // horizontal and vertical cut-off frequencies
      compModel.numModelValues = 3;
      values[1]                = c == 0 && lumaVariant ? 10 : 6;
      values[2]                = c == 0 && lumaVariant ? 3 : 6;
    }
    else
    {
      // the first auto-regressive coefficient (left and top), in units of 1 / ( 1 << log2ScaleFactor )
      compModel.numModelValues = 2;
      values[1]                = c == 0 && lumaVariant ? -8 : 12;
    }
  }
}

template<typename Pel>
static bool check_one_FilmGrainChromaFormat( vvdecColorFormat format, unsigned bitDepth, int modelId )
{
  static const char* formatNames[] = { "4:0:0", "4:2:0", "4:2:2", "4:4:4" };
  const int          subx          = format == VVDEC_CF_YUV444_PLANAR ? 1 : 2;
  const int          suby          = format == VVDEC_CF_YUV420_PLANAR || format == VVDEC_CF_YUV400_PLANAR ? 2 : 1;
  const int          width         = 512;
  const int          height        = 256;
  const int          chromaWidth   = format == VVDEC_CF_YUV400_PLANAR ? 0 : width / subx;
  const int          chromaHeight  = format == VVDEC_CF_YUV400_PLANAR ? 0 : height / suby;

  std::ostringstream sstm;
  sstm << "FilmGrain " << formatNames[format - VVDEC_CF_YUV400_PLANAR] << " bitDepth=" << bitDepth
       << " model=" << modelId;

  // Runs 0 and 1 use the same message, with different leftovers on the stack, and must give the same output. Run 2
  // changes only the luma model values, and must give the same chroma output.
  std::vector<Pel> pictures[3];
  for( int run = 0; run < 3; run++ )
  {
    auto fgc = std::make_unique<vvdecSEIFilmGrainCharacteristics>();
    fill_film_grain_characteristics( *fgc, modelId, run == 2 );
    try
    {
      FilmGrain filmGrain;
      filmGrain.updateFGC( fgc.get() );
      overwrite_stack( run == 1 ? 0x55 : 0xaa );
      pictures[run] = add_grain_to_flat_picture<Pel>( filmGrain, format, bitDepth, width, height, chromaWidth, chromaHeight );
    }
    catch( std::exception& e )
    {
      std::cout << "failed: " << sstm.str() << " threw: " << e.what() << "\n";
      return false;
    }
  }
  bool passed = true;
  if( pictures[0] != pictures[1] )
  {
    std::cout << "failed: " << sstm.str() << " output depends on uninitialized memory\n";
    passed = false;
  }
  if( !std::equal( pictures[0].begin() + width * height, pictures[0].end(), pictures[2].begin() + width * height ) )
  {
    std::cout << "failed: " << sstm.str() << " chroma output depends on the luma model values\n";
    passed = false;
  }

  const Pel  flat = Pel( 1 << ( bitDepth - 1 ) );
  const auto luma = grain_statistics( pictures[0].data(), width, height, 16, 16, flat );
  if( luma.blocksWithoutGrain )
  {
    std::cout << "failed: " << sstm.str() << " Y: " << luma.blocksWithoutGrain << " blocks without grain\n";
    passed = false;
  }
  for( int c = 1; c <= 2 && chromaWidth; c++ )
  {
    const Pel*   plane  = pictures[0].data() + width * height + ( c - 1 ) * chromaWidth * chromaHeight;
    const auto   chroma = grain_statistics( plane, chromaWidth, chromaHeight, 16 / subx, 16 / suby, flat );
    const double ratio  = chroma.strength / luma.strength;

    // With the same model values, the chroma grain is about as strong as the luma grain (a bit weaker in subsampled
    // planes). In 4:4:4, it also has the same spatial correlation, and in 4:2:2 with the frequency filtering model the
    // same vertical correlation, where the chroma samples are as far apart as the luma samples. The tolerances allow
    // for the grain of each plane coming from a single random 64x64 pattern.
    bool ok = chroma.blocksWithoutGrain == 0 && ratio > 0.5 && ratio < 1.5;
    if( format == VVDEC_CF_YUV444_PLANAR )
    {
      ok = ok && std::abs( ratio - 1 ) < 0.1 && std::abs( chroma.correlationRight - luma.correlationRight ) < 0.08;
    }
    if( format == VVDEC_CF_YUV444_PLANAR || ( format == VVDEC_CF_YUV422_PLANAR && modelId == 0 ) )
    {
      ok = ok && std::abs( chroma.correlationDown - luma.correlationDown ) < 0.08;
    }
    if( !ok )
    {
      std::cout << "failed: " << sstm.str() << " " << "YUV"[c] << ": " << chroma.blocksWithoutGrain
                << " blocks without grain, grain strength " << ratio << " times the luma grain strength, correlation"
                << " right " << chroma.correlationRight << " (luma " << luma.correlationRight << "), down "
                << chroma.correlationDown << " (luma " << luma.correlationDown << ")\n";
      passed = false;
    }
  }
  return passed;
}

static bool test_FilmGrainChromaFormats()
{
  bool passed = true;
  for( vvdecColorFormat format : { VVDEC_CF_YUV400_PLANAR, VVDEC_CF_YUV420_PLANAR, VVDEC_CF_YUV422_PLANAR, VVDEC_CF_YUV444_PLANAR } )
  {
    for( int modelId : { 0, 1 } )
    {
      passed = check_one_FilmGrainChromaFormat<uint8_t>( format, 8, modelId ) && passed;
      passed = check_one_FilmGrainChromaFormat<uint16_t>( format, 10, modelId ) && passed;
    }
  }
  return passed;
}

struct UnitTestEntry
{
  std::string name;
  bool ( *fn )();
};

static const UnitTestEntry test_suites[] = {
#if ENABLE_SIMD_OPT_ALF
    { "ALF", test_AdaptiveLoopFilter },
#endif
#if ENABLE_SIMD_OPT_INTRAPRED
    { "CiipBlend", test_CiipBlend },
#endif
#if ENABLE_SIMD_OPT_QUANT
    { "DeQuant", test_DeQuant },
#endif
    { "FilmGrainChromaFormats", test_FilmGrainChromaFormats },
#if ENABLE_SIMD_OPT && ( defined( TARGET_SIMD_X86 ) || defined( TARGET_SIMD_ARM ) )
    { "FilmGrainImpl", test_FilmGrainImpl },
#endif
#if ENABLE_SIMD_OPT_INTRAPRED
    { "GetLumaRecPixel420Collocated", test_GetLumaRecPixel420Collocated },
    { "GetLumaRecPixel420Left", test_GetLumaRecPixel420Left },
#endif
#if ENABLE_SIMD_OPT_INTRAPRED
    { "IntraPredAngleChroma", test_IntraPredAngleChroma },
    { "IntraPredAngleCore", test_IntraPredAngleCore },
    { "IntraPredAngPdpc", test_IntraPredAngPdpc },
    { "IntraPredHorVerPdpc", test_IntraPredHorVerPdpc },
    { "IntraPredPlanar", test_IntraPredPlanar },
#endif
#if ENABLE_SIMD_OPT_MCIF
    { "InterpolationFilter", test_InterpolationFilter },
#endif
#if ENABLE_SIMD_OPT_INTER
    { "InterPrediction", test_InterPrediction },
#endif
#if ENABLE_SIMD_DBLF
    { "LoopFilter", test_LoopFilter },
#endif
#if ENABLE_SIMD_OPT_INTRAPRED
    { "MipMatrixMul", test_MipMatrixMul },
    { "MipUpsampleHor", test_MipUpsampleHor },
#endif
#if ENABLE_SIMD_OPT_BUFFER
    { "PelBufferOps", test_PelBufferOps },
#endif
#if ENABLE_SIMD_OPT_PICTURE
    { "Picture", test_Picture },
#endif
#if ENABLE_SIMD_OPT_DIST
    { "RdCost", test_RdCost },
#endif
    { "RescalePlane", test_RescalePlane },
#if ENABLE_SIMD_OPT_SAO
    { "SAO", test_SampleAdaptiveOffset },
#endif
#if ENABLE_SIMD_TCOEFF_OPS
    { "TCoeffOps", test_TCoeffOps },
    { "InvLfnst", test_InvLfnst },
#endif
};

struct UnitTestArgs
{
  bool show_help = false;
  int seed;
  std::string simd;
  std::string testcase;
};

static inline std::string get_testcase_help_text()
{
  std::ostringstream sstm;
  sstm << "Run a single test suite. One of: ";
  bool first = true;
  for( const auto& entry : test_suites )
  {
    if( !first )
    {
      sstm << ", ";
    }
    first = false;
    sstm << entry.name;
  }
  return sstm.str();
}

UnitTestArgs parse_args( int argc, char* argv[] )
{
  UnitTestArgs args;
  args.seed = ( unsigned )time( NULL );

  for( int i = 1; i < argc; ++i )
  {
    const std::string argStr( argv[i] );
    if( argStr == "--help" || argStr == "-h" )
    {
      args.show_help = 1;
    }
    else if( argStr == "--seed" && i + 1 < argc )
    {
      args.seed = std::stoi( argv[++i] );
    }
    else if( ( argStr == "--testcase" || argStr == "-t" ) && i + 1 < argc )
    {
      args.testcase = argv[++i];
    }
    else
    {
      std::cerr << "Unknown argument: " << argStr << "\n";
      args.show_help = true;
    }
  }

  if( args.show_help )
  {
    std::cout << std::left
              << "    " << std::setw(20) << "--help, -h"     << "Show this help message\n"
              << "    " << std::setw(20) << "--seed"         << "Set random seed for running tests\n"
              << "    " << std::setw(20) << "--testcase, -t" << get_testcase_help_text() << "\n";
    exit( EXIT_SUCCESS );
  }

  return args;
}

int main( int argc, char* argv[] )
{
  UnitTestArgs args = parse_args( argc, argv );

  srand( args.seed );
  std::cout << "Running unit tests with seed=" << args.seed << ".\n\n";

  bool passed        = true;
  bool foundTestCase = false;
  for( const auto& entry : test_suites )
  {
    if( args.testcase == "" || args.testcase == entry.name )
    {
      foundTestCase = true;
      std::cout << "Running test suite: " << entry.name << "\n";
      passed = entry.fn() && passed;
    }
  }

  if( !foundTestCase )
  {
    std::cerr << "No test case was run for testcase \""<< args.testcase << "\". Please check the --testcase argument." << std::endl;
    exit( EXIT_FAILURE );
  }

  if( !passed )
  {
    printf( "\nerror: some tests failed for seed=%u!\n\n", args.seed );
    exit( EXIT_FAILURE );
  }

  printf( "\nsuccess: all tests passed!\n\n" );
}
