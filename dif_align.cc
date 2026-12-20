/*
* dif_align.cc -- DIF frame alignment for raw iso DVCPRO50 / DVCPRO HD capture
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
*
* You should have received a copy of the GNU General Public License
* along with this program; if not, write to the Free Software Foundation,
* Inc., 59 Temple Place - Suite 330, Boston, MA 02111-1307, USA.
*/

// This file has no libraw1394 / libiec61883 dependency so that it can be
// built and tested on its own (see tests/).

#include <string.h>

#include "dif_align.h"


int DifCipPayload( const unsigned char *data, unsigned int len,
	const unsigned char **payload )
{
	// 8-byte CIP header followed by the DIF blocks; empty packets
	// carry the CIP header only.
	if ( len <= 8 )
		return 0;
	// FMT = 0x00 (DV)
	if ( ( data[ 4 ] & 0x3F ) != 0x00 )
		return 0;
	*payload = data + 8;
	return len - 8;
}


DifFrameAligner::DifFrameAligner() :
	m_buf( NULL ), m_scratch( NULL ), m_capacity( 0 ), m_fill( 0 ),
	m_frameSize( 0 ), m_channels( 0 ), m_seqPerChannel( 0 ),
	m_sequences( 0 ), m_aligned( false ), m_locked( false ),
	m_resyncing( false ), m_discarded( 0 ), m_dropped( 0 ), m_locks( 0 ),
	m_resyncs( 0 )
{
}


DifFrameAligner::~DifFrameAligner()
{
	Free();
}


bool DifFrameAligner::Init( int frameSize, int channels )
{
	Free();
	if ( channels < 1 || frameSize <= 0 ||
		frameSize % ( channels * DIF_SEQUENCE_SIZE ) != 0 )
		return false;
	m_frameSize = frameSize;
	m_channels = channels;
	m_sequences = frameSize / DIF_SEQUENCE_SIZE;
	m_seqPerChannel = m_sequences / channels;
	// A frame plus the following header for the continuity check, plus
	// room for the packets that arrive meanwhile; then the scratch area.
	m_capacity = 2 * frameSize;
	m_buf = new unsigned char[ m_capacity + frameSize ];
	m_scratch = m_buf + m_capacity;
	m_dropped = 0;
	m_locks = 0;
	m_resyncs = 0;
	Reset();
	return true;
}


void DifFrameAligner::Free()
{
	delete[] m_buf;
	m_buf = NULL;
	m_scratch = NULL;
	m_capacity = 0;
	m_fill = 0;
	m_frameSize = 0;
	m_channels = 0;
	m_aligned = false;
	m_locked = false;
	m_resyncing = false;
}


void DifFrameAligner::Reset()
{
	m_fill = 0;
	m_aligned = false;
	m_locked = false;
	m_resyncing = false;
	m_discarded = 0;
}


void DifFrameAligner::Append( const unsigned char *data, int len )
{
	if ( m_buf == NULL )
		return;

	// Packets carry whole DIF blocks.  Keeping only whole blocks keeps the
	// buffer on the 80-byte DIF block grid even after a short packet.
	len -= len % DIF_BLOCK_SIZE;
	if ( len <= 0 )
		return;

	if ( m_fill + len > m_capacity )
	{
		// Only possible if the caller stopped draining GetFrame(); start
		// over rather than overrun.
		if ( m_locked )
		{
			m_dropped++;
			m_resyncs++;
		}
		Reset();
		if ( len > m_capacity )
			return;
	}
	memcpy( m_buf + m_fill, data, len );
	m_fill += len;
}


unsigned char *DifFrameAligner::GetFrame()
{
	if ( m_buf == NULL )
		return NULL;

	while ( true )
	{
		if ( !m_aligned && !Sync() )
			return NULL;

		// Wait for the whole frame plus the first block of the next one.
		if ( m_fill < m_frameSize + DIF_BLOCK_SIZE )
			return NULL;

		if ( CheckFrame() )
		{
			if ( m_resyncing )
			{
				// One frame was already counted when the lock was lost;
				// every further frame's worth of data discarded on the
				// way here counts too.
				int frames = ( m_discarded + m_frameSize - 1 ) / m_frameSize;
				if ( frames > 1 )
					m_dropped += frames - 1;
				m_resyncing = false;
			}
			if ( !m_locked )
				m_locks++;
			m_locked = true;
			return m_buf;
		}

		// The stream is broken somewhere in this frame (or right at the
		// start of the next one): drop it and search for the next start.
		if ( m_locked )
		{
			m_locked = false;
			m_resyncing = true;
			m_discarded = 0;
			m_dropped++;
			m_resyncs++;
		}
		m_aligned = false;
		Discard( DIF_BLOCK_SIZE );
	}
}


void DifFrameAligner::ConsumeFrame()
{
	if ( m_aligned && m_fill >= m_frameSize )
	{
		int remaining = m_fill - m_frameSize;
		if ( remaining > 0 )
			memmove( m_buf, m_buf + m_frameSize, remaining );
		m_fill = remaining;
		// CheckFrame() saw the next frame start at m_frameSize, so the
		// buffer is aligned again.
	}
}


int DifFrameAligner::TakeDroppedFrames()
{
	int n = m_dropped;
	m_dropped = 0;
	return n;
}


bool DifFrameAligner::Sync()
{
	for ( int off = 0; off + DIF_BLOCK_SIZE <= m_fill; off += DIF_BLOCK_SIZE )
	{
		if ( DifIsFrameStart( m_buf + off, m_channels ) )
		{
			Discard( off );
			m_aligned = true;
			return true;
		}
	}
	Discard( m_fill );
	return false;
}


bool DifFrameAligner::CheckFrame() const
{
	// Every DIF sequence header must be where the frame layout puts it:
	// channel 0 sequences 0..N-1, then channel 1, and so on.
	for ( int s = 0; s < m_sequences; s++ )
	{
		const unsigned char *block = m_buf + s * DIF_SEQUENCE_SIZE;
		if ( DifSct( block ) != 0 || DifDseq( block ) != s % m_seqPerChannel )
			return false;
	}
	// ...and the next frame must start exactly where this one ends, or
	// packets went missing at the end of this frame.
	return DifIsFrameStart( m_buf + m_frameSize, m_channels );
}


void DifFrameAligner::Discard( int bytes )
{
	if ( bytes <= 0 )
		return;
	if ( bytes > m_fill )
		bytes = m_fill;
	if ( m_resyncing )
		m_discarded += bytes;
	m_fill -= bytes;
	if ( m_fill > 0 )
		memmove( m_buf, m_buf + bytes, m_fill );
}


// Reorder and normalize DVCPRO HD channels.
//
// The camera sends 4 channels per DIF frame (480000 bytes).
// ffmpeg's 720p decoder reads 240000 bytes per frame
// (n_difchan=2), so it naturally splits our 480000 bytes
// into Frame A (ch0+1) and Frame B (ch2+3).
//
// Channel identity from camera byte1 lower nibble:
//   0x07: FSC=0, FSP=1  →  channel 0
//   0x0F: FSC=1, FSP=1  →  channel 1
//   0x03: FSC=0, FSP=0  →  channel 2
//   0x0B: FSC=1, FSP=0  →  channel 3
//
// FSP (bit 2) is critical for 720p: ffmpeg's decoder
// checks (buf[1] & 0x0C) to apply macroblock Y-coordinate
// displacement for Frame B.  Channels 2,3 must have FSP=0.
//
// Order by FSP (bit2): same mapping for 1080i and 720p.
void DifNormalizeHdFrame( unsigned char *frame, int frameSize, int apt,
	unsigned char *scratch )
{
	int channelSize = frameSize / 4;

	// Map each channel block to its channel index (FSC/FSP of its
	// first header, same for all formats)
	int srcPos[4] = { -1, -1, -1, -1 };
	bool permutation = true;
	for ( int ch = 0; ch < 4; ch++ )
	{
		int slot = DifChannel( frame + ch * channelSize, 4 );
		if ( srcPos[ slot ] >= 0 )
			permutation = false;
		srcPos[ slot ] = ch;
	}

	// Reorder if needed (and only if every channel was seen once;
	// otherwise moving blocks around would duplicate a channel)
	bool needReorder = false;
	for ( int i = 0; i < 4 && permutation; i++ )
		if ( srcPos[ i ] != i )
			needReorder = true;
	if ( needReorder )
	{
		memcpy( scratch, frame, frameSize );
		for ( int i = 0; i < 4; i++ )
			memcpy( frame + i * channelSize,
				scratch + srcPos[ i ] * channelSize, channelSize );
	}

	// Normalize DIF headers: set correct FSC, FSP, R,
	// and APT per channel index.
	//
	// Per-channel byte1 lower nibble (from ffmpeg dvenc.c):
	//   Ch0: FSC=0 FSP=1 R=11 → 0x07
	//   Ch1: FSC=1 FSP=1 R=11 → 0x0F
	//   Ch2: FSC=0 FSP=0 R=11 → 0x03
	//   Ch3: FSC=1 FSP=0 R=11 → 0x0B
	static const unsigned char chLower[4] =
		{ 0x07, 0x0F, 0x03, 0x0B };

	for ( int off = 0; off + DIF_BLOCK_SIZE <= frameSize;
		off += DIF_BLOCK_SIZE )
	{
		if ( DifSct( frame + off ) == 0 )
		{
			int chIdx = off / channelSize;
			if ( chIdx > 3 ) chIdx = 3;
			frame[ off + 1 ] = ( frame[ off + 1 ] & 0xF0 ) | chLower[ chIdx ];
			frame[ off + 4 ] = ( frame[ off + 4 ] & 0xF8 ) | ( apt & 0x07 );
		}
	}
}


void DifFixApt( unsigned char *frame, int frameSize, int apt )
{
	for ( int off = 0; off + DIF_BLOCK_SIZE <= frameSize;
		off += DIF_BLOCK_SIZE )
	{
		if ( DifSct( frame + off ) == 0 )
			frame[ off + 4 ] = ( frame[ off + 4 ] & 0xF8 ) | ( apt & 0x07 );
	}
}
