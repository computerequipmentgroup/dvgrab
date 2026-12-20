/*
* dif_align.h -- DIF frame alignment for raw iso DVCPRO50 / DVCPRO HD capture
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

#ifndef _DIF_ALIGN_H
#define _DIF_ALIGN_H 1

/// One DIF block (IEC 61834, SMPTE 314M, SMPTE 370M)
#define DIF_BLOCK_SIZE      80
/// One DIF sequence: 1 header, 2 subcode, 3 VAUX, 9 audio, 135 video blocks
#define DIF_SEQUENCE_SIZE   12000

/// Payload of a raw iso packet with a DV CIP header (FMT 0).
/// Returns the payload length (0 for an empty DV packet, -1 if the packet
/// is not a DV CIP packet) and points *payload at the DIF data following
/// the 8-byte CIP header.
int DifCipPayload( const unsigned char *data, unsigned int len,
	const unsigned char **payload );

/// Section type (SCT) of a DIF block: 0 header, 1 subcode, 2 VAUX,
/// 3 audio, 4 video.
inline int DifSct( const unsigned char *block )
{
	return ( block[ 0 ] >> 5 ) & 7;
}

/// DIF sequence number (DSEQ) of a DIF block.
inline int DifDseq( const unsigned char *block )
{
	return ( block[ 1 ] >> 4 ) & 0x0F;
}

/// Channel a DIF block belongs to, from FSC (byte 1 bit 3) and FSP
/// (byte 1 bit 2).  SMPTE 370M (DVCPRO HD, 4 channels): FSC=0/FSP=1 is
/// channel 0, FSC=1/FSP=1 channel 1, FSC=0/FSP=0 channel 2, FSC=1/FSP=0
/// channel 3 (for 720p channels 0+1 carry frame A, 2+3 frame B).  With
/// 1 or 2 channels (DV25, SMPTE 314M DVCPRO50) FSP is reserved and only
/// FSC counts.
inline int DifChannel( const unsigned char *block, int channels )
{
	int fsc = ( block[ 1 ] >> 3 ) & 1;
	int fsp = ( block[ 1 ] >> 2 ) & 1;
	if ( channels >= 4 )
		return fsc + 2 * ( 1 - fsp );
	return fsc;
}

/// True if this DIF block is the first block of a DIF frame: the header
/// block (SCT 0) of DIF sequence 0 of channel 0.
inline bool DifIsFrameStart( const unsigned char *block, int channels )
{
	return DifSct( block ) == 0 && DifDseq( block ) == 0 &&
		DifChannel( block, channels ) == 0;
}

/// Packet count meaning "packets were lost, but not how many".
#define DIF_GAP_UNKNOWN     ( -1 )

/** Finds lost isochronous packets from the CIP data block counter (DBC)
    and the receive cycle of every packet of the channel.

    DIF data alone cannot show a gap that is a whole number of frames long
    (every block lands where the frame layout expects it), so the aligner
    is told about every gap this class finds.

    - DBC (CIP header byte 3) counts data blocks modulo 256.  The step per
      data packet is learned from the stream (IEC 61883-1: one per 480-byte
      block, so 1 / 2 / 4 for DV25 / DVCPRO50 / DVCPRO HD) and trusted
      once it repeated a few times; then a different step is a gap.  Empty
      packets carry no data and their DBC is not checked.
    - The receive cycle (0..7999, libraw1394's `cycle`) advances by one per
      packet, empty ones included, so the cycles skipped give the length of
      a gap that DBC knows only modulo 256 blocks.  It is used only to size
      a gap, never to find one: libraw1394 synthesises it when the kernel
      has no receive timestamps.
    - libraw1394's `dropped` (packets the kernel dropped; always 0 with the
      juju firewire stack) also marks a gap.
*/
class DifPacketCounter
{
public:
	DifPacketCounter();
	void Reset();

	/// Feed every received packet of the channel that carries a DV CIP
	/// header, in order.  cycle: receive cycle, or -1 if not known; dbc:
	/// CIP DBC; data: the packet carries DIF blocks; dropped: packets the
	/// iso layer dropped right before this one.  Returns, for a data
	/// packet, the number of data packets lost right before it (0 if
	/// none, DIF_GAP_UNKNOWN if some but not how many); always 0 for an
	/// empty packet (a gap is reported with the next data packet).
	int Packet( int cycle, int dbc, bool data, unsigned int dropped );

	/// Gaps found so far.
	int GetGaps() const
	{
		return m_gaps;
	}

private:
	enum { TRUST = 8 };

	int m_lastCycle;
	int m_cycleRun;
	int m_lastDbc;
	int m_dbcStep;
	int m_dbcRun;
	bool m_dbcMismatch;
	/// gap seen on packets since the last data packet
	int m_pendingCycles;
	unsigned int m_pendingDropped;
	/// packets / data packets seen, for the data share of lost cycles
	unsigned int m_packets;
	unsigned int m_dataPackets;
	int m_gaps;
};

/** Reassembles whole DIF frames from a stream of raw iso packet payloads.

    Every DIF frame starts with the header block of DIF sequence 0 of
    channel 0.  The aligner locks onto that block and then checks each
    frame before handing it out: it must start with that block, every DIF
    sequence header must sit where the frame layout puts it (channels one
    after another, each with DSEQ 0..N-1, the channels of one frame all
    different), the last block must be the last video block of the last
    sequence, and no lost packet (see DifPacketCounter) may fall inside
    the frame.  A frame that fails the check is dropped and counted, and
    the aligner searches for the next frame start, so the stream recovers
    with the next whole frame.
*/
class DifFrameAligner
{
public:
	DifFrameAligner();
	~DifFrameAligner();

	/// Set the frame size (bytes) and number of DIF channels (1, 2 or 4)
	/// and allocate the buffer.  Returns false on a bad geometry.
	bool Init( int frameSize, int channels );
	void Free();
	/// Forget all buffered data and the current lock (counters are kept).
	void Reset();

	/// Append one packet payload.  lost: data packets lost right before
	/// this one (DifPacketCounter::Packet(); DIF_GAP_UNKNOWN for a gap of
	/// unknown length).  Only whole DIF blocks are kept; a short packet's
	/// partial block is discarded (the frame check catches the gap).
	/// Call GetFrame() until it returns NULL after every Append().
	void Append( const unsigned char *data, int len, int lost = 0 );

	/// The next verified frame (GetFrameSize() bytes, writable until
	/// ConsumeFrame()), or NULL if more data is needed.
	unsigned char *GetFrame();
	void ConsumeFrame();

	/// Camera frames lost (dropped as broken, or never received) since
	/// the last call.  Counted when the next whole frame arrives, from the
	/// data thrown away and the packets reported lost.
	int TakeDroppedFrames();

	int GetFrameSize() const
	{
		return m_frameSize;
	}
	int GetChannels() const
	{
		return m_channels;
	}
	bool IsLocked() const
	{
		return m_locked;
	}
	/// Times the lock was acquired (the first lock included).
	int GetLocks() const
	{
		return m_locks;
	}
	/// Times a frame failed the continuity check while locked.
	int GetResyncs() const
	{
		return m_resyncs;
	}
	/// Frames' worth of data received without a lock (since Init(),
	/// Reset() or the last lock); a stream that never locks has the wrong
	/// frame size or is not DVCPRO.
	int GetUnlockedFrames() const
	{
		return m_frameSize ? m_unlockedBytes / m_frameSize : 0;
	}
	/// Scratch area of GetFrameSize() bytes, not used by the aligner.
	unsigned char *GetScratch()
	{
		return m_scratch;
	}

private:
	// not copyable (owns its buffer)
	DifFrameAligner( const DifFrameAligner & );
	DifFrameAligner &operator=( const DifFrameAligner & );

	enum { MAX_GAPS = 16 };

	bool Sync();
	bool CheckFrame() const;
	void Discard( int bytes );
	void RemoveFront( int bytes );
	void LoseLock();

	unsigned char *m_buf;
	unsigned char *m_scratch;
	int m_capacity;
	int m_fill;
	int m_frameSize;
	int m_channels;
	int m_seqPerChannel;
	int m_sequences;
	/// largest packet payload seen (whole blocks), to size lost packets
	int m_packetSize;

	/// buffer offsets where packets were lost (data before and after an
	/// offset is not contiguous), ascending
	int m_gap[ MAX_GAPS ];
	int m_gapCount;

	/// m_buf starts at a frame start candidate
	bool m_aligned;
	/// the last frame passed the check: the stream is continuous
	bool m_locked;
	/// lock lost; the next whole frame counts at least one dropped frame
	bool m_resyncing;
	/// stream bytes not delivered since the last frame handed out (only
	/// counted once locked)
	long long m_missing;
	/// packets were reported lost since the last frame handed out
	bool m_lostSeen;
	int m_unlockedBytes;
	int m_dropped;
	int m_locks;
	int m_resyncs;
};

/// Reorder the four DVCPRO HD channels of a frame into channel order 0..3
/// (each channel is identified by the FSC/FSP bits of its first header)
/// and normalise every header block: FSC/FSP/reserved bits per channel
/// slot and APT set to apt.  scratch must hold frameSize bytes.
void DifNormalizeHdFrame( unsigned char *frame, int frameSize, int apt,
	unsigned char *scratch );

/// Set APT in every header block of a frame.
void DifFixApt( unsigned char *frame, int frameSize, int apt );

#endif
