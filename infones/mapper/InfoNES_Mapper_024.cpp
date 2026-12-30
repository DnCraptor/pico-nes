/*===================================================================*/
/*                                                                   */
/*                  Mapper 24 (Konami VRC6)                          */
/*                                                                   */
/*===================================================================*/

BYTE Map24_IRQ_Count;
BYTE Map24_IRQ_State;
BYTE Map24_IRQ_Latch;

/* The sound of VRC6: two pulse channels and a sawtooth */
struct Map24_Sound_tag Map24_Sound_Reg[ 3 ];
BYTE Map24_Sound_Ctrl;

/*-------------------------------------------------------------------*/
/*  Initialize Mapper 24                                             */
/*-------------------------------------------------------------------*/
void Map24_Init()
{
  /* Initialize Mapper */
  MapperInit = Map24_Init;

  /* Write to Mapper */
  MapperWrite = Map24_Write;

  /* Write to SRAM */
  MapperSram = Map0_Sram;

  /* Write to APU */
  MapperApu = Map0_Apu;

  /* Read from APU */
  MapperReadApu = Map0_ReadApu;

  /* Callback at VSync */
  MapperVSync = Map0_VSync;

  /* Callback at HSync */
  MapperHSync = Map24_HSync;

  /* Callback at PPU */
  MapperPPU = Map0_PPU;

  /* Callback at Rendering Screen ( 1:BG, 0:Sprite ) */
  MapperRenderScreen = Map0_RenderScreen;

  /* Set SRAM Banks */
  SRAMBANK = SRAM;

  /* Set ROM Banks */
  ROMBANK0 = ROMPAGE( 0 );
  ROMBANK1 = ROMPAGE( 1 );
  ROMBANK2 = ROMLASTPAGE( 1 );
  ROMBANK3 = ROMLASTPAGE( 0 );

  /* Set PPU Banks */
  if ( NesHeader.byVRomSize > 0 )
  {
    for ( int nPage = 0; nPage < 8; ++nPage )
      PPUBANK[ nPage ] = VROMPAGE( nPage );
    InfoNES_SetupChr();
  }

  /* Initialize IRQ Registers */
  Map24_IRQ_State = 0;

  /* Initialize the sound */
  for ( int i = 0; i < 3; ++i )
    Map24_Sound_Reg[ i ] = Map24_Sound_tag();
  Map24_Sound_Ctrl = 0;
  MapperSound = Map24_Sound;

  /* Set up wiring of the interrupt pin */
  K6502_Set_Int_Wiring( 1, 1 ); 
}

/*-------------------------------------------------------------------*/
/*  Mapper 24 Write Function                                         */
/*-------------------------------------------------------------------*/
void Map24_Write( WORD wAddr, BYTE byData )
{
  switch ( wAddr )
  {
    case 0x8000:
      /* Set ROM Banks: $8000 selects a 16 KB bank (two 8 KB pages), as in Map26 */
      ROMBANK0 = ROMPAGE( ( byData * 2 + 0 ) % ( NesHeader.byRomSize << 1) );
      ROMBANK1 = ROMPAGE( ( byData * 2 + 1 ) % ( NesHeader.byRomSize << 1) );
      break;

    /* Sound: the pulse channels at $9000-$9002 and $A000-$A002, the sawtooth
     * at $B000-$B002 */
    case 0x9000: case 0x9001: case 0x9002:
    case 0xa000: case 0xa001: case 0xa002:
    case 0xb000: case 0xb001: case 0xb002:
    {
      struct Map24_Sound_tag *pSound = &Map24_Sound_Reg[ ( wAddr >> 12 ) - 9 ];
      pSound->byReg[ wAddr & 3 ] = byData;
      if ( ( wAddr & 3 ) == 2 && !( byData & 0x80 ) )
        pSound->byStep = 0;     /* off: starts from the beginning */
      break;
    }

    case 0x9003:
      Map24_Sound_Ctrl = byData;
      break;

    case 0xb003:
      /* Name Table Mirroring */
      switch ( byData & 0x0c )
      {
        case 0x00:
          InfoNES_Mirroring( 1 );   /* Vertical */
          break;
        case 0x04:
          InfoNES_Mirroring( 0 );   /* Horizontal */
          break;
        case 0x08:
          InfoNES_Mirroring( 3 );   /* One Screen 0x2000 */
          break;
        case 0x0c:
          InfoNES_Mirroring( 2 );   /* One Screen 0x2400 */
          break;
      }
      break;

	  case 0xC000:
      ROMBANK2 = ROMPAGE( byData % ( NesHeader.byRomSize << 1) );
		  break;

	  case 0xD000:
      PPUBANK[ 0 ] = VROMPAGE( byData % ( NesHeader.byVRomSize << 3 ) );
      InfoNES_SetupChr();
      break;

	  case 0xD001:
      PPUBANK[ 1 ] = VROMPAGE( byData % ( NesHeader.byVRomSize << 3 ) );
      InfoNES_SetupChr();
      break;

	  case 0xD002:
      PPUBANK[ 2 ] = VROMPAGE( byData % ( NesHeader.byVRomSize << 3 ) );
      InfoNES_SetupChr();
      break;

	  case 0xD003:
      PPUBANK[ 3 ] = VROMPAGE( byData % ( NesHeader.byVRomSize << 3 ) );
      InfoNES_SetupChr();
      break;

	  case 0xE000:
      PPUBANK[ 4 ] = VROMPAGE( byData % ( NesHeader.byVRomSize << 3 ) );
      InfoNES_SetupChr();
      break;

	  case 0xE001:
      PPUBANK[ 5 ] = VROMPAGE( byData % ( NesHeader.byVRomSize << 3 ) );
      InfoNES_SetupChr();
      break;

	  case 0xE002:
      PPUBANK[ 6 ] = VROMPAGE( byData % ( NesHeader.byVRomSize << 3 ) );
      InfoNES_SetupChr();
      break;

	  case 0xE003:
      PPUBANK[ 7 ] = VROMPAGE( byData % ( NesHeader.byVRomSize << 3 ) );
      InfoNES_SetupChr();
      break;

	  case 0xF000:
			Map24_IRQ_Latch = byData;
	  	break;

	  /* Both $F001 and $F002 take back an IRQ that the CPU has not served yet */
	  case 0xF001:
			Map24_IRQ_State = byData & 0x03;
			if(Map24_IRQ_State & 0x02)
			{
				Map24_IRQ_Count = Map24_IRQ_Latch;
			}
			IRQ_State = IRQ_Wiring;
		  break;

	  case 0xF002:
			if(Map24_IRQ_State & 0x01)
			{
				Map24_IRQ_State |= 0x02;
			}
			else
			{
				Map24_IRQ_State &= 0x01;
			}
			IRQ_State = IRQ_Wiring;
		break;
  }
}

/*-------------------------------------------------------------------*/
/*  Mapper 24 H-Sync Function                                         */
/*-------------------------------------------------------------------*/
void Map24_HSync()
{
/*
 *  Callback at HSync
 *
 */
	if(Map24_IRQ_State & 0x02)
	{
	  if(Map24_IRQ_Count == 0xFF)
		{
			IRQ_REQ;
			Map24_IRQ_Count = Map24_IRQ_Latch;
		}
		else
		{
			Map24_IRQ_Count++;
		}
	}
}

/*-------------------------------------------------------------------*/
/*  Mapper 24 Sound Function                                         */
/*-------------------------------------------------------------------*/
const BYTE *Map24_Sound( int nSamples )
{
/*
 *  The sum of the three channels, 0 to 61, for up to MAPPER_SOUND_MAX samples
 *
 */
  static BYTE byWave[ MAPPER_SOUND_MAX ];
  const int nShift = ( Map24_Sound_Ctrl & 0x04 ) ? 8 : ( Map24_Sound_Ctrl & 0x02 ) ? 4 : 0;

  for ( int i = 0; i < nSamples; ++i )
    byWave[ i ] = 0;

  for ( int nCh = 0; nCh < 3; ++nCh )
  {
    struct Map24_Sound_tag *pSound = &Map24_Sound_Reg[ nCh ];
    const BYTE byCtrl = pSound->byReg[ 0 ];
    const int nFreq = ( pSound->byReg[ 2 ] & 0x0f ) << 8 | pSound->byReg[ 1 ];
    /* CPU clocks for a step, 16.16 as ApuCycleRate, those of a sample */
    const DWORD dwStep = ( DWORD )( ( nFreq >> nShift ) + 1 ) << 16;

    if ( !( pSound->byReg[ 2 ] & 0x80 ) )
      continue;
    if ( pSound->dwClocks > dwStep )
      pSound->dwClocks = dwStep;        /* the frequency has just gone up */

    for ( int i = 0; i < nSamples; ++i )
    {
      if ( !( Map24_Sound_Ctrl & 0x01 ) )
      {
        pSound->dwClocks += ApuCycleRate;
        while ( pSound->dwClocks >= dwStep )
        {
          pSound->dwClocks -= dwStep;
          if ( ++pSound->byStep >= ( nCh < 2 ? 16 : 14 ) )
            pSound->byStep = 0;
        }
      }

      if ( nCh == 2 )
        byWave[ i ] += ( BYTE )( ( byCtrl & 0x3f ) * ( pSound->byStep >> 1 ) ) >> 3;
      else if ( ( byCtrl & 0x80 ) || pSound->byStep <= ( byCtrl >> 4 ) )
        byWave[ i ] += byCtrl & 0x0f;
    }
  }
  return byWave;
}
