/*
* test_dif_align.cc -- tests for the raw iso DIF frame aligner (dif_align.cc)
* Copyright (C) 2026 computerequipmentgroup
*
* This program is free software; you can redistribute it and/or modify
* it under the terms of the GNU General Public License as published by
* the Free Software Foundation; either version 2 of the License, or
* (at your option) any later version.
*
* This program is distributed in the hope that it will be useful,
* but WITHOUT ANY WARRANTY; without even the implied warranty of
* MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
* GNU General Public License for more details.
*/

// Feeds synthetic isochronous packet streams through the same steps as
// iec61883Reader::RawDvIsoHandler (CIP filter, DifFrameAligner, DVCPRO HD
// channel reorder / header normalisation) and checks every frame that
// comes out.
//
// The synthetic DIF data follows IEC 61834 / SMPTE 314M / SMPTE 370M:
// 80-byte DIF blocks, DIF sequences of 150 blocks (1 header, 2 subcode,
// 3 VAUX, then 9 x (1 audio + 15 video)), block ID bytes SCT / DSEQ /
// FSC / FSP / DBN, channels sent one after another (channel 0 sequences
// 0..N-1, then channel 1, ...), N = 10 at 60 Hz and 12 at 50 Hz.  DVCPRO
// HD has 4 channels (720p: frame A = ch0+1, frame B = ch2+3), DVCPRO50
// 2 and DV25 1.  Packets carry an 8-byte CIP header (FMT 0, FN 0/1/2,
// FDF 50/60 + STYPE) and 480 / 960 / 1920 bytes of DIF blocks; empty
// CIP-only packets are mixed in as a camera sends them.  The headers of
// the HD streams carry APT 1, as the Panasonic HVX200 sends them.
//
// The CIP DBC counts the data blocks (480 bytes) of every data packet
// the camera sent, lost ones included (IEC 61883-1), and every packet
// uses one iso cycle; the receiver sees the cycle as libraw1394 reports
// it (real receive timestamps, synthesised, or a `dropped` count).
//
// Every DIF block carries a marker (camera frame, channel, sequence,
// block) in its last 8 bytes, so a test can tell whether an output frame
// is whole, from one camera frame and in channel order.

#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include <set>
#include <string>
#include <vector>

#include "../dif_align.h"

using std::set;
using std::string;
using std::vector;

struct Format
{
	const char *name;
	int channels;
	int seqPerChannel;  // 10 at 60 Hz, 12 at 50 Hz
	int payload;        // DIF bytes per full packet
	int fn;             // CIP FN: 0 DV25, 1 DVCPRO50, 2 DVCPRO HD
	int stype;          // VAUX VS / CIP FDF STYPE
	int dsf;            // 1 = 50 Hz system
	int cameraApt;      // APT in the camera's header blocks
	int fixApt;         // APT the reader writes (-1 = untouched)

	int FrameSize() const
	{
		return channels * seqPerChannel * DIF_SEQUENCE_SIZE;
	}
	int ChannelSize() const
	{
		return seqPerChannel * DIF_SEQUENCE_SIZE;
	}
	int PacketsPerFrame() const
	{
		return FrameSize() / payload;
	}
};

static const Format formats[] =
{
	// name                  ch seq payload fn stype dsf apt fix
	{ "DV25 525/60",          1, 10,  480, 0, 0x00, 0, 0, -1 },
	{ "DV25 625/50",          1, 12,  480, 0, 0x00, 1, 0, -1 },
	{ "DVCPRO50 525/60",      2, 10,  960, 1, 0x04, 0, 1, -1 },
	{ "DVCPRO50 625/50",      2, 12,  960, 1, 0x04, 1, 1, -1 },
	{ "DVCPRO HD 1080i60",    4, 10, 1920, 2, 0x14, 0, 1, 4 },
	{ "DVCPRO HD 1080i50",    4, 12, 1920, 2, 0x14, 1, 1, 4 },
	{ "DVCPRO HD 720p60",     4, 10, 1920, 2, 0x18, 0, 1, 4 },
	{ "DVCPRO HD 720p50",     4, 12, 1920, 2, 0x18, 1, 1, 4 },
};
static const int formatCount = sizeof( formats ) / sizeof( formats[ 0 ] );

static int failures = 0;
static int checks = 0;

#define CHECK( cond, ... ) \
	do { \
		checks++; \
		if ( !( cond ) ) \
		{ \
			failures++; \
			fprintf( stderr, "FAIL %s:%d: ", __FILE__, __LINE__ ); \
			fprintf( stderr, __VA_ARGS__ ); \
			fprintf( stderr, "\n" ); \
		} \
	} while ( 0 )

// Small deterministic PRNG so failures can be reproduced from the seed.
static unsigned int rngState = 1;
static unsigned int Rand()
{
	rngState = rngState * 1103515245u + 12345u;
	return ( rngState >> 8 ) & 0xFFFFFF;
}
static int RandRange( int lo, int hi )   // inclusive
{
	return lo + ( int )( Rand() % ( unsigned int )( hi - lo + 1 ) );
}


// ---------------------------------------------------------------------
// Synthetic camera
// ---------------------------------------------------------------------

static void WriteMarker( unsigned char *block, int frame, int ch, int seq,
	int blk )
{
	block[ 72 ] = frame >> 24;
	block[ 73 ] = frame >> 16;
	block[ 74 ] = frame >> 8;
	block[ 75 ] = frame;
	block[ 76 ] = ch;
	block[ 77 ] = seq;
	block[ 78 ] = blk >> 8;
	block[ 79 ] = blk;
}

static void ReadMarker( const unsigned char *block, int *frame, int *ch,
	int *seq, int *blk )
{
	*frame = ( block[ 72 ] << 24 ) | ( block[ 73 ] << 16 ) |
		( block[ 74 ] << 8 ) | block[ 75 ];
	*ch = block[ 76 ];
	*seq = block[ 77 ];
	*blk = ( block[ 78 ] << 8 ) | block[ 79 ];
}

// Expected SCT and DBN of block blk (0..149) of a DIF sequence.
static void BlockLayout( int blk, int *sct, int *dbn )
{
	if ( blk == 0 )
	{
		*sct = 0;
		*dbn = 0;
	}
	else if ( blk < 3 )
	{
		*sct = 1;
		*dbn = blk - 1;
	}
	else if ( blk < 6 )
	{
		*sct = 2;
		*dbn = blk - 3;
	}
	else
	{
		int i = ( blk - 6 ) / 16;
		int j = ( blk - 6 ) % 16;
		if ( j == 0 )
		{
			*sct = 3;
			*dbn = i;
		}
		else
		{
			*sct = 4;
			*dbn = i * 15 + j - 1;
		}
	}
}

// Section type IDs as in ffmpeg's dvenc.c (SCT in bits 7-5, the rest 1s
// or arbitrary bits).
static const unsigned char sctByte0[ 5 ] = { 0x1F, 0x3F, 0x56, 0x76, 0x96 };

// One DIF sequence of channel ch of camera frame 'frame'.
static void MakeSequence( unsigned char *out, const Format &f, int frame,
	int ch, int seq )
{
	int fsc = ch & 1;
	int fsp = f.channels >= 4 ? 1 - ( ch >> 1 ) : 1;
	unsigned char id1 = ( seq << 4 ) | ( fsc << 3 ) | ( fsp << 2 ) | 3;

	for ( int blk = 0; blk < 150; blk++ )
	{
		unsigned char *b = out + blk * DIF_BLOCK_SIZE;
		int sct, dbn;
		BlockLayout( blk, &sct, &dbn );
		b[ 0 ] = sctByte0[ sct ];
		b[ 1 ] = id1;
		b[ 2 ] = dbn;
		if ( sct == 0 )
		{
			// Header: DSF, APT, TF1..3 / AP1..3 (IEC 61834, SMPTE 314M/370M)
			memset( b + 3, 0xFF, 77 );
			b[ 3 ] = ( f.dsf << 7 ) | 0x3F;
			b[ 4 ] = 0xF8 | f.cameraApt;
			b[ 5 ] = 0x78 | f.cameraApt;
			b[ 6 ] = 0x78 | f.cameraApt;
			b[ 7 ] = 0x78 | f.cameraApt;
		}
		else if ( sct == 1 || sct == 2 )
		{
			memset( b + 3, 0xFF, 77 );
			if ( sct == 2 && dbn == 0 )
			{
				// VS pack: PC3 = 50/60 | STYPE
				b[ 3 ] = 0x60;
				b[ 6 ] = ( f.dsf << 5 ) | f.stype;
				// VSC pack
				b[ 8 ] = 0x61;
			}
		}
		else
		{
			for ( int k = 3; k < 72; k++ )
				b[ k ] = Rand();
		}
		WriteMarker( b, frame, ch, seq, blk );
	}
}

// One camera frame, channels sent in txOrder (normally 0, 1, 2, 3).
static void MakeFrame( unsigned char *out, const Format &f, int frame,
	const int *txOrder )
{
	for ( int k = 0; k < f.channels; k++ )
		for ( int s = 0; s < f.seqPerChannel; s++ )
			MakeSequence( out + k * f.ChannelSize() + s * DIF_SEQUENCE_SIZE,
				f, frame, txOrder[ k ], s );
}


// ---------------------------------------------------------------------
// Stream with faults
// ---------------------------------------------------------------------

struct DataPacket
{
	bool lost;
	int keep;   // payload bytes delivered (short packet), -1 = all
};

struct Stream
{
	const Format *f;
	int frames;
	vector< unsigned char > bytes;
	vector< DataPacket > packets;
	set< int > corrupted;  // frames with an invalid header
	int start;  // first data packet the receiver sees

	void Build( const Format &fmt, int n, const int *txOrder )
	{
		f = &fmt;
		frames = n;
		bytes.resize( ( size_t ) n * fmt.FrameSize() );
		for ( int i = 0; i < n; i++ )
			MakeFrame( &bytes[ ( size_t ) i * fmt.FrameSize() ], fmt, i, txOrder );
		packets.assign( ( size_t ) n * fmt.PacketsPerFrame(), DataPacket() );
		for ( size_t i = 0; i < packets.size(); i++ )
		{
			packets[ i ].lost = false;
			packets[ i ].keep = -1;
		}
		corrupted.clear();
		start = 0;
	}
	int Index( int frame, int j ) const
	{
		return frame * f->PacketsPerFrame() + j;
	}
	int Received( int i ) const
	{
		if ( i < start || packets[ i ].lost )
			return 0;
		if ( packets[ i ].keep >= 0 )
			return packets[ i ].keep - packets[ i ].keep % DIF_BLOCK_SIZE;
		return f->payload;
	}
	void Lose( int first, int n )
	{
		for ( int i = first; i < first + n; i++ )
			packets[ i ].lost = true;
	}
	// The frames a correct receiver delivers: every frame received whole.
	vector< int > Expected() const
	{
		vector< int > out;
		int ppf = f->PacketsPerFrame();
		for ( int fr = 0; fr < frames; fr++ )
		{
			bool whole = corrupted.count( fr ) == 0;
			for ( int j = 0; j < ppf && whole; j++ )
				whole = Received( Index( fr, j ) ) == f->payload;
			if ( whole )
				out.push_back( fr );
		}
		return out;
	}
	// Camera frames lost between the first and the last delivered frame.
	int ExpectedDropped() const
	{
		vector< int > e = Expected();
		if ( e.empty() )
			return 0;
		return e.back() - e.front() + 1 - ( int ) e.size();
	}
	// Corrupt the DSEQ of one header block (an invalid packet).
	void CorruptHeader( int frame, int ch, int seq )
	{
		unsigned char *b = &bytes[ ( size_t ) frame * f->FrameSize() +
			ch * f->ChannelSize() + seq * DIF_SEQUENCE_SIZE ];
		b[ 1 ] = ( b[ 1 ] & 0x0F ) | ( ( ( seq + 5 ) % 16 ) << 4 );
		corrupted.insert( frame );
	}
	// Flip the FSC bit of a frame's first header (a bit error that hides
	// the frame start).
	void CorruptFrameStart( int frame )
	{
		bytes[ ( size_t ) frame * f->FrameSize() + 1 ] ^= 0x08;
		corrupted.insert( frame );
	}
};

static void CipHeader( unsigned char *h, const Format &f, int dbc, int fmt )
{
	h[ 0 ] = 0x01;                          // EOH0=0, SID
	h[ 1 ] = 0x78;                          // DBS = 120 quadlets
	h[ 2 ] = f.fn << 6;                     // FN, QPC=0, SPH=0
	h[ 3 ] = dbc;                           // DBC
	h[ 4 ] = 0x80 | fmt;                    // EOH1=1, FMT
	h[ 5 ] = ( f.dsf << 7 ) | ( f.stype << 2 ); // FDF: 50/60, STYPE
	h[ 6 ] = 0xFF;                          // SYT
	h[ 7 ] = 0xFF;
}


// ---------------------------------------------------------------------
// Receiver (mirrors iec61883Reader::RawDvIsoHandler)
// ---------------------------------------------------------------------

/// What the iso layer tells about lost packets
enum IsoInfo
{
	ISO_CYCLES,     // juju with receive timestamps: real cycle per packet
	ISO_NO_CYCLES,  // no usable cycle (synthesised as consecutive)
	ISO_DROPPED     // old raw1394 kernel ABI: `dropped` count, no cycles
};

struct Receiver
{
	const Format *f;
	DifPacketCounter counter;
	DifFrameAligner aligner;
	vector< int > frames;
	int dropped;
	int bad;
	int lateCounts;   // frames whose preceding losses were not counted yet
	string name;
	IsoInfo iso;
	bool dbcUsable;   // false: the camera sends DBC 0 in every packet
	// iso state of the sender
	int cycle;
	int dbcBase;
	int synthCycle;
	unsigned int pendingDropped;

	void Init( const Format &fmt, const string &caseName,
		IsoInfo isoInfo = ISO_CYCLES, bool dbc = true )
	{
		f = &fmt;
		name = caseName;
		iso = isoInfo;
		dbcUsable = dbc;
		counter.Reset();
		aligner.Init( fmt.FrameSize(), fmt.channels );
		frames.clear();
		dropped = 0;
		bad = 0;
		lateCounts = 0;
		cycle = RandRange( 0, 7999 );
		dbcBase = RandRange( 0, 255 );
		synthCycle = RandRange( 0, 7999 );
		pendingDropped = 0;
	}

	void Restart()
	{
		counter.Reset();
		aligner.Reset();
	}

	bool VerifyFrame( const unsigned char *frame, int *camFrame )
	{
		int frameSize = f->FrameSize();
		int channelSize = f->ChannelSize();
		int first, ch, seq, blk;
		ReadMarker( frame, &first, &ch, &seq, &blk );
		*camFrame = first;
		for ( int off = 0; off < frameSize; off += DIF_BLOCK_SIZE )
		{
			const unsigned char *b = frame + off;
			int fr;
			ReadMarker( b, &fr, &ch, &seq, &blk );
			int eCh = off / channelSize;
			int eSeq = ( off % channelSize ) / DIF_SEQUENCE_SIZE;
			int eBlk = ( off % DIF_SEQUENCE_SIZE ) / DIF_BLOCK_SIZE;
			if ( fr != first || ch != eCh || seq != eSeq || blk != eBlk )
			{
				fprintf( stderr, "  %s: frame %d offset %d holds camera "
					"frame %d ch %d seq %d blk %d, expected frame %d ch %d "
					"seq %d blk %d\n", name.c_str(), first, off, fr, ch, seq,
					blk, first, eCh, eSeq, eBlk );
				return false;
			}
			int sct, dbn;
			BlockLayout( blk, &sct, &dbn );
			if ( DifSct( b ) != sct || b[ 2 ] != dbn || DifDseq( b ) != seq )
			{
				fprintf( stderr, "  %s: bad block ID at offset %d\n",
					name.c_str(), off );
				return false;
			}
			if ( sct == 0 && f->fixApt >= 0 )
			{
				// rpster's normalisation: FSC/FSP/reserved per slot, APT
				static const unsigned char chLower[ 4 ] =
					{ 0x07, 0x0F, 0x03, 0x0B };
				if ( f->channels == 4 && ( b[ 1 ] & 0x0F ) != chLower[ eCh ] )
				{
					fprintf( stderr, "  %s: header at %d has byte1 %02x\n",
						name.c_str(), off, b[ 1 ] );
					return false;
				}
				if ( ( b[ 4 ] & 0x07 ) != f->fixApt )
				{
					fprintf( stderr, "  %s: header at %d has APT %d\n",
						name.c_str(), off, b[ 4 ] & 7 );
					return false;
				}
			}
			if ( sct == 0 && f->fixApt < 0 && ( b[ 4 ] & 0x07 ) != f->cameraApt )
			{
				fprintf( stderr, "  %s: header at %d was modified\n",
					name.c_str(), off );
				return false;
			}
		}
		return true;
	}

	// One received packet, as RawDvIsoHandler sees it
	void Packet( const unsigned char *data, unsigned int len, int tag,
		int pktCycle, unsigned int pktDropped )
	{
		if ( tag != 1 )
			return;
		const unsigned char *payload = NULL;
		int payloadLen = DifCipPayload( data, len, &payload );
		if ( payloadLen < 0 )
			return;
		int lost = counter.Packet( pktCycle, data[ 3 ], payloadLen > 0,
			pktDropped );
		if ( payloadLen == 0 )
			return;
		aligner.Append( payload, payloadLen, lost );
		unsigned char *frame;
		while ( ( frame = aligner.GetFrame() ) != NULL )
		{
			// The frames lost before this one are known when it comes
			// out (the reader posts them first, for -lockstep).
			dropped += aligner.TakeDroppedFrames();
			if ( f->fixApt >= 0 && f->FrameSize() >= 480000 )
				DifNormalizeHdFrame( frame, f->FrameSize(), f->fixApt,
					aligner.GetScratch() );
			else if ( f->fixApt >= 0 )
				DifFixApt( frame, f->FrameSize(), f->fixApt );
			int camFrame = -1;
			if ( !VerifyFrame( frame, &camFrame ) )
				bad++;
			if ( !frames.empty() && dropped != camFrame - frames.front() -
				( int ) frames.size() )
				lateCounts++;
			frames.push_back( camFrame );
			aligner.ConsumeFrame();
		}
		dropped += aligner.TakeDroppedFrames();
	}

	// The sender puts one packet on the bus per cycle; a lost packet
	// still uses up its cycle.
	void Send( unsigned char *pkt, unsigned int len, bool lost )
	{
		int c = cycle;
		cycle = ( cycle + 1 ) % 8000;
		if ( lost )
		{
			pendingDropped++;
			return;
		}
		int pktCycle = -1;
		unsigned int pktDropped = 0;
		if ( iso == ISO_CYCLES )
			pktCycle = c | ( RandRange( 0, 7 ) << 13 );  // seconds bits
		else if ( iso == ISO_NO_CYCLES )
		{
			pktCycle = synthCycle;
			synthCycle = ( synthCycle + 1 ) % 8000;
		}
		else
			pktDropped = pendingDropped;
		pendingDropped = 0;
		Packet( pkt, len, 1, pktCycle, pktDropped );
	}

	// Send a stream: a few foreign packets first, then the data packets
	// from s.start on with an empty CIP packet before every 15th (lost
	// too inside a burst).  DBC counts the data blocks of every data
	// packet the camera sent, lost ones included.
	void Feed( const Stream &s, int from = -1, int to = -1 )
	{
		unsigned char pkt[ 8 + 1920 ];
		if ( from < 0 )
		{
			// MPEG2-TS (FMT 0x20) and a non-CIP packet must be ignored
			CipHeader( pkt, *f, 0, 0x20 );
			memset( pkt + 8, 0, f->payload );
			Packet( pkt, 8 + f->payload, 1, -1, 0 );
			Packet( pkt, 8 + f->payload, 0, -1, 0 );
			from = s.start;
		}
		if ( to < 0 )
			to = s.packets.size();
		int step = f->payload / 480;
		for ( int i = from; i < to; i++ )
		{
			int dbc = dbcUsable ? ( dbcBase + i * step ) & 0xFF : 0;
			if ( i % 15 == 14 )
			{
				CipHeader( pkt, *f, dbc, 0 );
				Send( pkt, 8, s.packets[ i ].lost && i > 0 &&
					s.packets[ i - 1 ].lost );
			}
			int len = s.packets[ i ].keep >= 0 ? s.packets[ i ].keep : f->payload;
			CipHeader( pkt, *f, dbc, 0 );
			memcpy( pkt + 8, &s.bytes[ ( size_t ) i * f->payload ], len );
			Send( pkt, 8 + len, s.packets[ i ].lost );
		}
	}
};


// ---------------------------------------------------------------------
// Test cases
// ---------------------------------------------------------------------

static string Join( const vector< int > &v )
{
	string s;
	char buf[ 16 ];
	for ( size_t i = 0; i < v.size(); i++ )
	{
		snprintf( buf, sizeof( buf ), "%s%d", i ? "," : "", v[ i ] );
		s += buf;
	}
	return s;
}

static const char *IsoName( IsoInfo iso )
{
	return iso == ISO_CYCLES ? "cycles" : iso == ISO_NO_CYCLES ?
		"no cycles" : "dropped count";
}

// Run one stream and compare against what a correct receiver delivers:
// every whole frame, nothing else, and the frames in between counted as
// dropped.  exactDrops false: the receiver cannot know the length of a
// long gap (no cycles, DBC wraps), so it must count between 1 per fault
// and the real number.  resyncs: frames broken while locked (-1: any).
static void RunCase( const Stream &s, const string &caseName, int resyncs,
	IsoInfo iso = ISO_CYCLES, bool exactDrops = true, bool dbc = true )
{
	string name = caseName + " [" + IsoName( iso ) + ( dbc ? "" : ", DBC 0" ) + "]";
	Receiver r;
	r.Init( *s.f, name, iso, dbc );
	r.Feed( s );
	vector< int > expected = s.Expected();
	int expectDropped = s.ExpectedDropped();

	CHECK( r.bad == 0, "%s: %d broken frame(s) delivered", name.c_str(), r.bad );
	CHECK( r.frames == expected, "%s: delivered [%s], expected [%s]",
		name.c_str(), Join( r.frames ).c_str(), Join( expected ).c_str() );
	if ( exactDrops )
	{
		CHECK( r.dropped == expectDropped, "%s: dropped %d, expected %d",
			name.c_str(), r.dropped, expectDropped );
		CHECK( r.lateCounts == 0, "%s: %d frame(s) out before the losses "
			"ahead of them were counted", name.c_str(), r.lateCounts );
	}
	else
		CHECK( r.dropped >= ( resyncs > 0 ? resyncs : 1 ) &&
			r.dropped <= expectDropped, "%s: dropped %d, expected 1..%d",
			name.c_str(), r.dropped, expectDropped );
	if ( resyncs >= 0 )
		CHECK( r.aligner.GetResyncs() == resyncs, "%s: %d resyncs, expected %d",
			name.c_str(), r.aligner.GetResyncs(), resyncs );
}

static const int normalOrder[ 4 ] = { 0, 1, 2, 3 };
static const int kFrames = 8;

static string CaseName( const Format &f, const char *what, int a = -1,
	int b = -1 )
{
	char buf[ 160 ];
	if ( b >= 0 )
		snprintf( buf, sizeof( buf ), "%s: %s (%d, %d)", f.name, what, a, b );
	else if ( a >= 0 )
		snprintf( buf, sizeof( buf ), "%s: %s (%d)", f.name, what, a );
	else
		snprintf( buf, sizeof( buf ), "%s: %s", f.name, what );
	return buf;
}

// Start capture at a random packet inside channel ch of frame 0.
static int StartInChannel( const Format &f, int ch )
{
	int ppc = f.PacketsPerFrame() / f.channels;
	return ch * ppc + RandRange( ch == 0 ? 1 : 0, ppc - 1 );
}

static int RandomStart( const Format &f )
{
	return StartInChannel( f, RandRange( 0, f.channels - 1 ) );
}

static void TestFormat( const Format &f )
{
	Stream s;
	int ppf = f.PacketsPerFrame();
	// DBC wraps every 256 blocks: 256 / blocks per packet data packets
	int dbcWrap = 256 / ( f.payload / 480 );

	// Clean stream, capture starting in every channel (incl. at the very
	// first packet): every whole frame comes out, the last one too,
	// nothing dropped.
	s.Build( f, kFrames, normalOrder );
	s.start = 0;
	RunCase( s, CaseName( f, "clean, start at frame start" ), 0 );
	for ( int ch = 0; ch < f.channels; ch++ )
	{
		s.start = StartInChannel( f, ch );
		RunCase( s, CaseName( f, "clean, start in channel", ch, s.start ), 0 );
	}

	// One lost packet in the middle of a frame, at its first and at its
	// last packet, starting in a random channel: only that frame is lost,
	// whatever the iso layer tells, even with an unusable DBC.
	int cases[ 3 ] = { RandRange( 1, ppf - 2 ), 0, ppf - 1 };
	for ( int c = 0; c < 3; c++ )
	{
		s.Build( f, kFrames, normalOrder );
		s.start = RandomStart( f );
		int d = 3, j = cases[ c ];
		s.packets[ s.Index( d, j ) ].lost = true;
		RunCase( s, CaseName( f, "lost packet", d, j ), 1 );
		RunCase( s, CaseName( f, "lost packet", d, j ), 1, ISO_NO_CYCLES );
		RunCase( s, CaseName( f, "lost packet", d, j ), 1, ISO_DROPPED );
		RunCase( s, CaseName( f, "lost packet", d, j ), 1, ISO_NO_CYCLES,
			true, false );
	}

	// A short packet (truncated payload)
	for ( int c = 0; c < 3; c++ )
	{
		s.Build( f, kFrames, normalOrder );
		s.start = RandomStart( f );
		int d = 4, j = c == 0 ? 0 : RandRange( 0, ppf - 1 );
		int keep = c == 1 ? 40 : RandRange( 1, f.payload - 1 );
		s.packets[ s.Index( d, j ) ].keep = keep;
		RunCase( s, CaseName( f, "short packet", j, keep ), 1 );
	}

	// Burst losses starting in mid-frame: of more than a frame, and of
	// exactly 1..3 frames' worth of data packets (a gap the DIF layout
	// alone cannot see: every block lands where a frame expects it).
	for ( int k = 0; k <= 3; k++ )
	{
		s.Build( f, kFrames + 4, normalOrder );
		s.start = RandomStart( f );
		int first = s.Index( 3, RandRange( 1, ppf - 1 ) );
		int n = k == 0 ? ppf + RandRange( 1, ppf / 2 ) : k * ppf;
		s.Lose( first, n );
		RunCase( s, CaseName( f, "burst loss", first, n ), 1 );
		RunCase( s, CaseName( f, "burst loss", first, n ), 1, ISO_DROPPED );
		// Without cycles only DBC tells the gap's length, modulo its wrap
		RunCase( s, CaseName( f, "burst loss", first, n ), 1, ISO_NO_CYCLES,
			n < dbcWrap );
	}

	// Whole frames lost at a frame boundary: nothing is broken, frames
	// before and after come out and the gap is counted.
	for ( int k = 1; k <= 3; k++ )
	{
		s.Build( f, kFrames + 4, normalOrder );
		s.start = RandomStart( f );
		s.Lose( s.Index( 3, 0 ), k * ppf );
		RunCase( s, CaseName( f, "frames lost at a boundary", k ), 0 );
		RunCase( s, CaseName( f, "frames lost at a boundary", k ), 0,
			ISO_NO_CYCLES, k * ppf < dbcWrap );
	}

	// Only empty packets lost: nothing to drop
	{
		s.Build( f, kFrames, normalOrder );
		s.start = RandomStart( f );
		Receiver r;
		r.Init( f, CaseName( f, "lost empty packets" ), ISO_CYCLES );
		// Feed by hand: drop the empty packet before data packet 14 + 15m
		unsigned char pkt[ 8 + 1920 ];
		int step = f.payload / 480;
		for ( int i = s.start; i < ( int ) s.packets.size(); i++ )
		{
			int dbc = ( r.dbcBase + i * step ) & 0xFF;
			if ( i % 15 == 14 )
			{
				CipHeader( pkt, f, dbc, 0 );
				r.Send( pkt, 8, i % 45 == 44 );
			}
			CipHeader( pkt, f, dbc, 0 );
			memcpy( pkt + 8, &s.bytes[ ( size_t ) i * f.payload ], f.payload );
			r.Send( pkt, 8 + f.payload, false );
		}
		CHECK( r.frames == s.Expected() && r.dropped == 0 && r.bad == 0 &&
			r.aligner.GetResyncs() == 0, "%s: delivered [%s], dropped %d",
			r.name.c_str(), Join( r.frames ).c_str(), r.dropped );
	}

	// An invalid header in the middle of a frame
	{
		s.Build( f, kFrames, normalOrder );
		s.start = RandomStart( f );
		s.CorruptHeader( 3, f.channels - 1, f.seqPerChannel / 2 );
		RunCase( s, CaseName( f, "corrupt header" ), 1 );
	}

	// A bit error in a frame's first header costs that frame only
	{
		s.Build( f, kFrames, normalOrder );
		s.start = RandomStart( f );
		s.CorruptFrameStart( 4 );
		RunCase( s, CaseName( f, "corrupt frame start" ), 1 );
	}

	// Two lost packets in different frames
	{
		s.Build( f, kFrames + 2, normalOrder );
		s.start = RandomStart( f );
		s.packets[ s.Index( 2, RandRange( 1, ppf - 1 ) ) ].lost = true;
		s.packets[ s.Index( 6, RandRange( 1, ppf - 1 ) ) ].lost = true;
		RunCase( s, CaseName( f, "two lost packets" ), 2 );
	}

	// Random trials: random start, one random fault
	for ( int t = 0; t < 12; t++ )
	{
		s.Build( f, kFrames, normalOrder );
		s.start = RandRange( 0, ppf - 1 );
		int d = RandRange( 2, kFrames - 3 ), j = RandRange( 0, ppf - 1 );
		int kind = RandRange( 0, 1 );
		if ( kind == 0 )
			s.packets[ s.Index( d, j ) ].lost = true;
		else
			s.packets[ s.Index( d, j ) ].keep = RandRange( 0, f.payload - 1 );
		RunCase( s, CaseName( f, kind ? "random short packet" : "random lost packet",
			s.start, s.Index( d, j ) ), 1, ( IsoInfo ) RandRange( 0, 2 ) );
	}

	// Reader restart (-record-start re-arm, interactive stop/start): a
	// new receive starts somewhere else in the stream and locks again
	// without counting anything as dropped.
	{
		s.Build( f, kFrames, normalOrder );
		Receiver r;
		r.Init( f, CaseName( f, "restart" ) );
		r.Feed( s, 0, s.Index( 3, ppf / 3 ) );
		size_t before = r.frames.size();
		r.Restart();
		int restart = s.Index( 4, RandRange( 1, ppf - 1 ) );
		r.cycle = RandRange( 0, 7999 );
		r.Feed( s, restart, -1 );
		vector< int > want;
		for ( int i = 0; i < 3; i++ )
			want.push_back( i );
		for ( int i = 5; i < kFrames; i++ )
			want.push_back( i );
		CHECK( r.bad == 0, "%s: broken frames", r.name.c_str() );
		CHECK( before == 3 && r.frames == want, "%s: delivered [%s]",
			r.name.c_str(), Join( r.frames ).c_str() );
		CHECK( r.dropped == 0, "%s: dropped %d", r.name.c_str(), r.dropped );
	}
}

// The camera may send the four DVCPRO HD channels in another order (the
// fork reorders them by FSC/FSP); as long as channel 0 leads, output
// frames must still be whole and in channel order.
static void TestHdChannelOrder( const Format &f )
{
	static const int orders[][ 4 ] =
		{ { 0, 2, 1, 3 }, { 0, 1, 3, 2 }, { 0, 3, 2, 1 } };
	for ( int o = 0; o < 3; o++ )
	{
		Stream s;
		s.Build( f, kFrames, orders[ o ] );
		s.start = RandRange( 0, f.PacketsPerFrame() - 1 );
		RunCase( s, CaseName( f, "channel order", orders[ o ][ 1 ],
			orders[ o ][ 2 ] ), 0 );
		s.packets[ s.Index( 3, RandRange( 1, f.PacketsPerFrame() - 1 ) ) ].lost = true;
		RunCase( s, CaseName( f, "channel order + lost packet",
			orders[ o ][ 1 ], orders[ o ][ 2 ] ), 1 );
	}
}

// With a camera whose DBC is useless, the DIF layout still catches a
// lost stretch of whole channels: the frame would repeat a channel.
static void TestChannelGap( const Format &f )
{
	if ( f.channels < 2 )
		return;
	int ppc2 = 2 * f.ChannelSize() / f.payload;   // two channels' packets
	Stream s;
	s.Build( f, kFrames, normalOrder );
	s.start = RandomStart( f );
	int first = s.Index( 3, f.channels == 4 ? 0 : RandRange( 1, 5 ) );
	if ( f.channels == 4 )
		first += RandRange( 1, 5 );
	int n = f.channels == 4 ? ppc2 : ppc2 / 2;
	s.Lose( first, n );
	RunCase( s, CaseName( f, "lost whole channels, DBC unusable", first, n ),
		1, ISO_NO_CYCLES, false, false );
}

// A frame size that does not match the stream never locks; the reader
// can tell (GetUnlockedFrames) and warn.
static void TestWrongFrameSize()
{
	const Format &f50 = formats[ 5 ];   // 1080i50
	const Format &f60 = formats[ 4 ];   // 1080i60
	for ( int w = 0; w < 2; w++ )
	{
		const Format &stream = w ? f60 : f50;
		const Format &assumed = w ? f50 : f60;
		Stream s;
		s.Build( stream, kFrames, normalOrder );
		s.start = RandomStart( stream );
		Receiver r;
		r.Init( stream, CaseName( stream, "wrong frame size" ) );
		r.aligner.Init( assumed.FrameSize(), assumed.channels );
		r.Feed( s );
		CHECK( r.frames.empty() && r.dropped == 0 && !r.aligner.IsLocked() &&
			r.aligner.GetUnlockedFrames() >= ( kFrames - 2 ) * stream.FrameSize() /
			assumed.FrameSize(), "%s: frames %d, unlocked frames %d",
			r.name.c_str(), ( int ) r.frames.size(), r.aligner.GetUnlockedFrames() );
	}
}

// DifPacketCounter on its own: packets of one channel, one data packet
// in 16 slots replaced by an empty one, lost slots chosen by the test.
struct CounterRun
{
	DifPacketCounter c;
	int slot, dataSent, dbc, cycle, step;
	unsigned int pending;

	void Init( int dbcStep )
	{
		c.Reset();
		slot = 0;
		dataSent = 0;
		dbc = RandRange( 0, 255 );
		cycle = RandRange( 0, 7999 );
		step = dbcStep;
		pending = 0;
	}
	// Send one slot; returns the counter's answer (0 for empty packets)
	// or -2 if the slot was lost.  *wasData: it was a data packet.
	int Slot( bool lost, IsoInfo iso, bool *wasData )
	{
		bool data = slot % 16 != 15;
		*wasData = data;
		int pktCycle = cycle;
		int pktDbc = dbc;
		slot++;
		cycle = ( cycle + 1 ) % 8000;
		if ( data )
		{
			dbc = ( dbc + step ) & 0xFF;
			dataSent++;
		}
		if ( lost )
		{
			pending++;
			return -2;
		}
		unsigned int dropped = iso == ISO_DROPPED ? pending : 0;
		pending = 0;
		return c.Packet( iso == ISO_CYCLES ? pktCycle : -1, pktDbc, data,
			dropped );
	}
};

static void TestPacketCounter()
{
	static const int steps[ 3 ] = { 1, 2, 4 };
	for ( int si = 0; si < 3; si++ )
	{
		for ( int iso = 0; iso < 3; iso++ )
		{
			// Gaps of every length class: exact with cycles or a dropped
			// count, modulo the DBC wrap without them.
			for ( int t = 0; t < 60; t++ )
			{
				CounterRun r;
				r.Init( steps[ si ] );
				bool data;
				int bad = 0;
				for ( int i = 0; i < 200; i++ )
					if ( r.Slot( false, ( IsoInfo ) iso, &data ) != 0 )
						bad++;
				int n = t < 20 ? RandRange( 1, 20 ) : t < 40 ?
					RandRange( 20, 700 ) : RandRange( 700, 3000 );
				int lostData = 0;
				for ( int i = 0; i < n; i++ )
				{
					r.Slot( true, ( IsoInfo ) iso, &data );
					lostData += data;
				}
				// the next data packet reports the gap
				int got = 0;
				do
					got = r.Slot( false, ( IsoInfo ) iso, &data );
				while ( !data );
				int wrap = 256 / steps[ si ];
				int want = iso == ISO_NO_CYCLES ? lostData % wrap : lostData;
				CHECK( bad == 0 && got == want, "counter step %d %s: %d slots "
					"(%d data) lost, got %d, expected %d (%d false gaps)",
					steps[ si ], IsoName( ( IsoInfo ) iso ), n, lostData, got,
					want, bad );
				for ( int i = 0; i < 100; i++ )
					if ( r.Slot( false, ( IsoInfo ) iso, &data ) != 0 )
						bad++;
				CHECK( bad == 0, "counter step %d: false gaps after a gap",
					steps[ si ] );
			}
		}
	}

	// The DBC step changes (another format): relearned, at most one gap
	{
		CounterRun r;
		r.Init( 4 );
		bool data;
		int gaps = 0;
		for ( int i = 0; i < 100; i++ )
			gaps += r.Slot( false, ISO_CYCLES, &data ) != 0;
		r.step = 2;
		for ( int i = 0; i < 400; i++ )
			gaps += r.Slot( false, ISO_CYCLES, &data ) != 0;
		CHECK( gaps <= 1, "DBC step change: %d gaps", gaps );
	}

	// A camera with DBC 0 everywhere: never trusted, no gaps
	{
		DifPacketCounter c;
		int gaps = 0;
		for ( int i = 0; i < 1000; i++ )
			gaps += c.Packet( i % 8000, 0, i % 16 != 15, 0 ) != 0;
		CHECK( gaps == 0, "DBC 0: %d gaps", gaps );
	}

	// Cycles that jump (no timestamps, batch boundaries) but DBC is
	// continuous: no gap
	{
		DifPacketCounter c;
		int gaps = 0, cyc = 0, dbc = 0;
		for ( int i = 0; i < 2000; i++ )
		{
			cyc = ( cyc + ( i % 40 == 39 ? 3 : 1 ) ) % 8000;
			bool data = i % 16 != 15;
			gaps += c.Packet( cyc, dbc, data, 0 ) != 0;
			if ( data )
				dbc = ( dbc + 4 ) & 0xFF;
		}
		CHECK( gaps == 0, "jumping cycles: %d gaps", gaps );
	}

	// A DBC jump that is no whole number of packets: a gap of unknown
	// length without cycles
	{
		DifPacketCounter c;
		int dbc = 0;
		for ( int i = 0; i < 50; i++, dbc += 4 )
			c.Packet( -1, dbc & 0xFF, true, 0 );
		int got = c.Packet( -1, ( dbc + 6 ) & 0xFF, true, 0 );
		CHECK( got == DIF_GAP_UNKNOWN, "odd DBC jump: got %d", got );
	}
}

static void TestHelpers()
{
	// Channel identity from FSC/FSP (reserved bits ignored)
	unsigned char b[ DIF_BLOCK_SIZE ];
	memset( b, 0xFF, sizeof( b ) );
	b[ 0 ] = 0x1F;
	b[ 2 ] = 0;
	static const unsigned char lower[ 4 ] = { 0x07, 0x0F, 0x03, 0x0B };
	for ( int ch = 0; ch < 4; ch++ )
	{
		b[ 1 ] = lower[ ch ];
		CHECK( DifChannel( b, 4 ) == ch, "DifChannel %02x", b[ 1 ] );
		b[ 1 ] = lower[ ch ] & 0x0C;
		CHECK( DifChannel( b, 4 ) == ch, "DifChannel %02x", b[ 1 ] );
		CHECK( DifIsFrameStart( b, 4 ) == ( ch == 0 ), "frame start ch %d", ch );
	}
	b[ 1 ] = 0x07;
	CHECK( DifChannel( b, 2 ) == 0, "DVCPRO50 ch0" );
	b[ 1 ] = 0x0F;
	CHECK( DifChannel( b, 2 ) == 1, "DVCPRO50 ch1" );
	b[ 1 ] = 0x03;  // FSP reserved for DVCPRO50: still channel 0
	CHECK( DifChannel( b, 2 ) == 0, "DVCPRO50 FSP ignored" );
	CHECK( DifIsFrameStart( b, 2 ), "DVCPRO50 frame start" );
	b[ 1 ] = 0x17;  // DSEQ 1
	CHECK( !DifIsFrameStart( b, 4 ), "DSEQ 1 is no frame start" );
	b[ 1 ] = 0x07;
	b[ 0 ] = 0x3F;  // subcode
	CHECK( !DifIsFrameStart( b, 4 ), "subcode is no frame start" );

	// CIP filter
	unsigned char pkt[ 8 + 480 ];
	memset( pkt, 0, sizeof( pkt ) );
	const unsigned char *payload = NULL;
	pkt[ 4 ] = 0x80;
	CHECK( DifCipPayload( pkt, 8, &payload ) == 0, "empty CIP packet" );
	CHECK( DifCipPayload( pkt, 4, &payload ) < 0, "no CIP header" );
	CHECK( DifCipPayload( pkt, sizeof( pkt ), &payload ) == 480 &&
		payload == pkt + 8, "DV packet" );
	pkt[ 4 ] = 0xA0;
	CHECK( DifCipPayload( pkt, sizeof( pkt ), &payload ) < 0, "MPEG2-TS packet" );
	CHECK( DifCipPayload( pkt, 8, &payload ) < 0, "empty MPEG2-TS packet" );

	// Bad geometry
	DifFrameAligner a;
	CHECK( !a.Init( 100000, 4 ), "frame size not a multiple of the channels" );
	CHECK( a.GetFrame() == NULL, "no frame without Init" );
	CHECK( a.Init( 480000, 4 ), "DVCPRO HD geometry" );
}

int main( int argc, char **argv )
{
	unsigned int seed = argc > 1 ? strtoul( argv[ 1 ], NULL, 0 ) : 20261220;
	rngState = seed;
	printf( "test_dif_align: seed %u\n", seed );

	TestHelpers();
	TestPacketCounter();
	printf( "  %-20s %s\n", "packet counter", failures ? "FAILED" : "ok" );
	for ( int i = 0; i < formatCount; i++ )
	{
		int before = failures;
		TestFormat( formats[ i ] );
		TestChannelGap( formats[ i ] );
		if ( formats[ i ].channels == 4 )
			TestHdChannelOrder( formats[ i ] );
		printf( "  %-20s %s\n", formats[ i ].name,
			failures == before ? "ok" : "FAILED" );
	}
	{
		int before = failures;
		TestWrongFrameSize();
		printf( "  %-20s %s\n", "wrong frame size",
			failures == before ? "ok" : "FAILED" );
	}

	printf( "%d checks, %d failure(s)\n", checks, failures );
	return failures ? 1 : 0;
}
