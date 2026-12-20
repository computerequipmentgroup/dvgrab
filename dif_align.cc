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
	if ( len < 8 )
		return -1;
	// FMT = 0x00 (DV)
	if ( ( data[ 4 ] & 0x3F ) != 0x00 )
		return -1;
	*payload = data + 8;
	return len - 8;
}


DifPacketCounter::DifPacketCounter()
{
	Reset();
}


void DifPacketCounter::Reset()
{
	m_lastCycle = -1;
	m_cycleRun = 0;
	m_lastDbc = -1;
	m_dbcStep = 0;
	m_dbcRun = 0;
	m_dbcMismatch = false;
	m_pendingCycles = 0;
	m_pendingDropped = 0;
	m_packets = 0;
	m_dataPackets = 0;
	m_gaps = 0;
}


int DifPacketCounter::Packet( int cycle, int dbc, bool data,
	unsigned int dropped )
{
	m_packets++;
	if ( data )
		m_dataPackets++;
	if ( m_packets >= ( 1u << 20 ) )
	{
		m_packets /= 2;
		m_dataPackets /= 2;
	}

	// Receive cycle: one per packet.  Once it has advanced by one for a
	// while, the cycles it skips are packets that never arrived.
	if ( cycle >= 0 && ( cycle & 0x1FFF ) < 8000 )
	{
		int c = cycle & 0x1FFF;
		if ( m_lastCycle >= 0 )
		{
			int d = ( c - m_lastCycle + 8000 ) % 8000;
			if ( d == 1 )
			{
				if ( m_cycleRun < TRUST )
					m_cycleRun++;
			}
			else if ( d > 1 && m_cycleRun >= TRUST )
				m_pendingCycles += d - 1;
			else
				m_cycleRun = 0;
		}
		m_lastCycle = c;
	}
	else
	{
		m_lastCycle = -1;
		m_cycleRun = 0;
	}
	m_pendingDropped += dropped;

	if ( !data )
		return 0;

	// DBC of the data packets: a step that differs from the learned one
	// is a gap of (delta - step) blocks, modulo 256.
	bool dbcGap = false;
	bool residueKnown = true;
	int residue = 0;
	dbc &= 0xFF;
	if ( m_lastDbc >= 0 )
	{
		int delta = ( dbc - m_lastDbc ) & 0xFF;
		if ( m_dbcRun >= TRUST && delta != m_dbcStep && !m_dbcMismatch )
		{
			dbcGap = true;
			m_dbcMismatch = true;
			int blocks = ( delta - m_dbcStep ) & 0xFF;
			if ( blocks % m_dbcStep == 0 )
				residue = blocks / m_dbcStep;
			else
				residueKnown = false;
		}
		else if ( delta == m_dbcStep && delta > 0 )
		{
			m_dbcMismatch = false;
			if ( m_dbcRun < TRUST )
				m_dbcRun++;
		}
		else
		{
			// Still learning, or a second odd step in a row: the step
			// itself changed (or the DBC is not usable); learn it again.
			m_dbcStep = delta;
			m_dbcRun = delta > 0 ? 1 : 0;
			m_dbcMismatch = false;
		}
	}
	m_lastDbc = dbc;
	bool dbcTrusted = m_dbcRun >= TRUST;
	// DBC repeats every 256 blocks, i.e. every 256 / step data packets
	int modulus = dbcTrusted && 256 % m_dbcStep == 0 ? 256 / m_dbcStep : 0;

	// Packets of any kind (data or empty) lost before this one
	int lostCycles = m_pendingCycles;
	int lostPackets = ( int ) m_pendingDropped > lostCycles ?
		( int ) m_pendingDropped : lostCycles;
	bool droppedGap = m_pendingDropped > 0;
	m_pendingCycles = 0;
	m_pendingDropped = 0;
	// share of data packets among all packets (the rest are empty)
	double share = m_packets >= 64 ?
		( double ) m_dataPackets / m_packets : 15.0 / 16.0;

	int lost = 0;
	if ( modulus > 0 && residueKnown )
	{
		// Exact modulo the DBC wrap; the lost cycles tell which of
		// residue, residue + modulus, ... it was: the one nearest to the
		// data packets expected in that many cycles.  If none is near
		// (cycles unreliable), DBC wins.
		lost = residue;
		if ( lostPackets > 0 )
		{
			double est = share * lostPackets;
			double tolerance = 2.5 + lostPackets / 16.0;
			double bestDist = tolerance;
			for ( int n = residue; n <= lostPackets; n += modulus )
			{
				double dist = n > est ? n - est : est - n;
				if ( dist <= bestDist )
				{
					bestDist = dist;
					lost = n;
				}
			}
		}
	}
	else if ( dbcGap || droppedGap )
	{
		// A gap DBC cannot size
		if ( lostPackets > 0 )
		{
			lost = ( int ) ( share * lostPackets + 0.5 );
			if ( lost < 1 )
				lost = 1;
		}
		else
			lost = DIF_GAP_UNKNOWN;
	}
	if ( lost != 0 )
		m_gaps++;
	return lost;
}


DifFrameAligner::DifFrameAligner() :
	m_buf( NULL ), m_scratch( NULL ), m_capacity( 0 ), m_fill( 0 ),
	m_frameSize( 0 ), m_channels( 0 ), m_seqPerChannel( 0 ),
	m_sequences( 0 ), m_packetSize( 0 ), m_gapCount( 0 ),
	m_aligned( false ), m_locked( false ), m_resyncing( false ),
	m_missing( 0 ), m_lostSeen( false ), m_unlockedBytes( 0 ), m_dropped( 0 ), m_locks( 0 ),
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
	if ( channels < 1 || channels > 4 || frameSize <= 0 ||
		frameSize % ( channels * DIF_SEQUENCE_SIZE ) != 0 )
		return false;
	m_frameSize = frameSize;
	m_channels = channels;
	m_sequences = frameSize / DIF_SEQUENCE_SIZE;
	m_seqPerChannel = m_sequences / channels;
	// A frame plus room for the packets that arrive meanwhile; then the
	// scratch area.
	m_capacity = 2 * frameSize;
	m_buf = new unsigned char[ m_capacity + frameSize ];
	m_scratch = m_buf + m_capacity;
	m_dropped = 0;
	m_locks = 0;
	m_resyncs = 0;
	m_packetSize = 0;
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
	m_gapCount = 0;
	m_aligned = false;
	m_locked = false;
	m_resyncing = false;
}


void DifFrameAligner::Reset()
{
	m_fill = 0;
	m_gapCount = 0;
	m_aligned = false;
	m_locked = false;
	m_resyncing = false;
	m_missing = 0;
	m_lostSeen = false;
	m_unlockedBytes = 0;
}


void DifFrameAligner::LoseLock()
{
	if ( m_locked )
	{
		m_locked = false;
		m_resyncing = true;
		m_resyncs++;
	}
}


void DifFrameAligner::Append( const unsigned char *data, int len, int lost )
{
	if ( m_buf == NULL )
		return;

	// Packets carry whole DIF blocks.  Keeping only whole blocks keeps the
	// buffer on the 80-byte DIF block grid even after a short packet.
	len -= len % DIF_BLOCK_SIZE;

	if ( lost != 0 )
	{
		// Packets went missing here.  The data on either side does not
		// belong to one frame unless the gap falls on a frame boundary.
		if ( m_locked || m_resyncing )
		{
			m_lostSeen = true;
			if ( lost > 0 )
				m_missing += ( long long ) lost *
					( m_packetSize > len ? m_packetSize : len );
		}
		if ( m_fill > 0 )
		{
			if ( m_gapCount == MAX_GAPS )
			{
				// Only if the caller stopped draining GetFrame()
				LoseLock();
				Discard( m_fill );
				m_aligned = false;
			}
			else if ( m_gapCount == 0 || m_gap[ m_gapCount - 1 ] != m_fill )
				m_gap[ m_gapCount++ ] = m_fill;
		}
	}

	if ( len <= 0 )
		return;
	if ( len > m_packetSize )
		m_packetSize = len;

	if ( m_fill + len > m_capacity )
	{
		// Only possible if the caller stopped draining GetFrame(); start
		// over rather than overrun.
		LoseLock();
		Discard( m_fill );
		m_aligned = false;
		if ( len > m_capacity )
			return;
	}
	memcpy( m_buf + m_fill, data, len );
	m_fill += len;
	if ( !m_locked && m_unlockedBytes < ( 1 << 30 ) )
		m_unlockedBytes += len;
}


unsigned char *DifFrameAligner::GetFrame()
{
	if ( m_buf == NULL )
		return NULL;

	while ( true )
	{
		if ( !m_aligned && !Sync() )
			return NULL;

		// Wait for the whole frame (its last block proves it complete)
		if ( m_fill < m_frameSize )
			return NULL;

		if ( CheckFrame() )
		{
			if ( m_locked || m_resyncing )
			{
				// Everything not delivered since the last frame: the
				// data thrown away and the packets that never arrived.
				// A frame broken, or data packets lost between two whole
				// frames, is at least one frame.
				int frames = ( int ) ( ( m_missing + m_frameSize / 2 ) /
					m_frameSize );
				if ( ( m_resyncing || m_lostSeen ) && frames < 1 )
					frames = 1;
				m_dropped += frames;
			}
			m_missing = 0;
			m_lostSeen = false;
			m_resyncing = false;
			if ( !m_locked )
				m_locks++;
			m_locked = true;
			m_unlockedBytes = 0;
			return m_buf;
		}

		// The stream is broken somewhere in this frame: drop it and
		// search for the next start, after the first gap inside the frame
		// if there is one (nothing before it can be part of a whole frame).
		LoseLock();
		m_aligned = false;
		int skip = DIF_BLOCK_SIZE;
		for ( int i = 0; i < m_gapCount; i++ )
			if ( m_gap[ i ] > 0 && m_gap[ i ] < m_frameSize )
			{
				skip = m_gap[ i ];
				break;
			}
		Discard( skip );
	}
}


void DifFrameAligner::ConsumeFrame()
{
	// The next frame starts right after this one; GetFrame() checks it.
	if ( m_aligned && m_fill >= m_frameSize )
		RemoveFront( m_frameSize );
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
	// It starts with the header of channel 0, sequence 0...
	if ( !DifIsFrameStart( m_buf, m_channels ) )
		return false;

	// ...no packets were lost inside it...
	for ( int i = 0; i < m_gapCount; i++ )
		if ( m_gap[ i ] > 0 && m_gap[ i ] < m_frameSize )
			return false;

	// ...every DIF sequence header is where the frame layout puts it:
	// channel 0 sequences 0..N-1, then the next channel, and so on...
	for ( int s = 0; s < m_sequences; s++ )
	{
		const unsigned char *block = m_buf + s * DIF_SEQUENCE_SIZE;
		if ( DifSct( block ) != 0 || DifDseq( block ) != s % m_seqPerChannel )
			return false;
	}

	// ...its channels are all different (a lost stretch of whole
	// channels would repeat one)...
	int seen = 0;
	int channelSize = m_frameSize / m_channels;
	for ( int ch = 0; ch < m_channels; ch++ )
	{
		int id = DifChannel( m_buf + ch * channelSize, m_channels );
		if ( seen & ( 1 << id ) )
			return false;
		seen |= 1 << id;
	}

	// ...and it ends with the last video block of the last sequence, or
	// packets went missing at its end (the next frame's data moved in).
	const unsigned char *last = m_buf + m_frameSize - DIF_BLOCK_SIZE;
	return DifSct( last ) == 4 && DifDseq( last ) == m_seqPerChannel - 1 &&
		last[ 2 ] == 134;
}


void DifFrameAligner::Discard( int bytes )
{
	if ( bytes <= 0 )
		return;
	if ( bytes > m_fill )
		bytes = m_fill;
	if ( m_locked || m_resyncing )
		m_missing += bytes;
	RemoveFront( bytes );
}


void DifFrameAligner::RemoveFront( int bytes )
{
	if ( bytes > m_fill )
		bytes = m_fill;
	m_fill -= bytes;
	if ( m_fill > 0 )
		memmove( m_buf, m_buf + bytes, m_fill );
	// Gaps at or before the new start no longer matter; one at the end
	// still does (the data after it has not arrived yet).
	int n = 0;
	for ( int i = 0; i < m_gapCount; i++ )
		if ( m_gap[ i ] - bytes > 0 && m_gap[ i ] - bytes <= m_fill )
			m_gap[ n++ ] = m_gap[ i ] - bytes;
	m_gapCount = n;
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
