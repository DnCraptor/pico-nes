/*===================================================================*/
/*                                                                   */
/*        InfoNES_MapperState.cpp : the mappers in quick saves       */
/*                                                                   */
/*===================================================================*/

/* The variables of every mapper: a new one has to be listed here, after those
 * the mapper already has: a file without it still loads.  Mappers 4 and 30 save
 * theirs in save_state().  Not listed: what depends on the cartridge header or
 * never changes, and Map5_Late, empty between the lines. */
#define S(no, v) {no, sizeof(v), (void *)&v}
const struct MapperState_tag MapperStateTable[] = {
    S(1, Map1_Regs), S(1, Map1_Cnt), S(1, Map1_Latch), S(1, Map1_Last_Write_Addr),
    S(1, Map1_256K_base), S(1, Map1_swap), S(1, Map1_bank1), S(1, Map1_bank2), S(1, Map1_bank3),
    S(1, Map1_bank4), S(1, Map1_HI1), S(1, Map1_HI2),
#if !PICO_RP2040
    S(5, Map5_Wram), S(5, Map5_Ex_Ram), S(5, Map5_Ex_Vram), S(5, Map5_Ex_Nam),
    S(5, Map5_Prg_Reg), S(5, Map5_Wram_Reg), S(5, Map5_Chr_Reg), S(5, Map5_IRQ_Enable),
    S(5, Map5_IRQ_Status), S(5, Map5_IRQ_Line), S(5, Map5_Value0), S(5, Map5_Value1),
    S(5, Map5_Wram_Protect0), S(5, Map5_Wram_Protect1), S(5, Map5_Prg_Size),
    S(5, Map5_Chr_Size), S(5, Map5_Gfx_Mode),
#endif
    S(9, latch1), S(9, latch2),
    S(10, latch3), S(10, latch4),
    S(16, Map16_Regs), S(16, Map16_IRQ_Enable), S(16, Map16_IRQ_Cnt), S(16, Map16_IRQ_Latch),
    S(17, Map17_IRQ_Enable), S(17, Map17_IRQ_Cnt), S(17, Map17_IRQ_Latch),
    S(18, Map18_Regs), S(18, Map18_IRQ_Enable), S(18, Map18_IRQ_Latch), S(18, Map18_IRQ_Cnt),
#if !PICO_RP2040
    S(19, Map19_Chr_Ram), S(19, Map19_Regs), S(19, Map19_IRQ_Enable), S(19, Map19_IRQ_Cnt),
#endif
    S(21, Map21_Regs), S(21, Map21_IRQ_Enable), S(21, Map21_IRQ_Cnt), S(21, Map21_IRQ_Latch),
    S(23, Map23_Regs), S(23, Map23_IRQ_Enable), S(23, Map23_IRQ_Cnt), S(23, Map23_IRQ_Latch),
    S(24, Map24_IRQ_Count), S(24, Map24_IRQ_State), S(24, Map24_IRQ_Latch),
    S(24, Map24_Sound_Reg), S(24, Map24_Sound_Ctrl),
    S(25, Map25_Bank_Selector), S(25, Map25_VBank), S(25, Map25_IRQ_Count),
    S(25, Map25_IRQ_State), S(25, Map25_IRQ_Latch),
    S(26, Map24_IRQ_State), S(26, Map24_IRQ_Count), S(26, Map24_IRQ_Latch),
    S(26, Map24_Sound_Reg), S(26, Map24_Sound_Ctrl),
    S(32, Map32_Saved),
    S(33, Map33_Regs), S(33, Map33_Switch), S(33, Map33_IRQ_Enable), S(33, Map33_IRQ_Cnt),
    S(40, Map40_IRQ_Enable), S(40, Map40_Line_To_IRQ),
    S(41, Map41_Regs),
    S(42, Map42_IRQ_Cnt), S(42, Map42_IRQ_Enable),
    S(43, Map43_IRQ_Cnt), S(43, Map43_IRQ_Enable),
    S(44, Map44_Regs), S(44, Map44_Rom_Bank), S(44, Map44_Prg0), S(44, Map44_Prg1),
    S(44, Map44_Chr01), S(44, Map44_Chr23), S(44, Map44_Chr4), S(44, Map44_Chr5),
    S(44, Map44_Chr6), S(44, Map44_Chr7), S(44, Map44_IRQ_Enable), S(44, Map44_IRQ_Cnt),
    S(44, Map44_IRQ_Latch),
    S(45, Map45_Regs), S(45, Map45_P), S(45, Map45_Prg0), S(45, Map45_Prg1), S(45, Map45_Prg2),
    S(45, Map45_Prg3), S(45, Map45_C), S(45, Map45_Chr0), S(45, Map45_Chr1), S(45, Map45_Chr2),
    S(45, Map45_Chr3), S(45, Map45_Chr4), S(45, Map45_Chr5), S(45, Map45_Chr6),
    S(45, Map45_Chr7), S(45, Map45_IRQ_Enable), S(45, Map45_IRQ_Cnt), S(45, Map45_IRQ_Latch),
    S(46, Map46_Regs),
    S(47, Map47_Regs), S(47, Map47_Rom_Bank), S(47, Map47_Prg0), S(47, Map47_Prg1),
    S(47, Map47_Chr01), S(47, Map47_Chr23), S(47, Map47_Chr4), S(47, Map47_Chr5),
    S(47, Map47_Chr6), S(47, Map47_Chr7), S(47, Map47_IRQ_Enable), S(47, Map47_IRQ_Cnt),
    S(47, Map47_IRQ_Latch),
    S(48, Map48_Regs), S(48, Map48_IRQ_Enable), S(48, Map48_IRQ_Cnt),
    S(49, Map49_Regs), S(49, Map49_Prg0), S(49, Map49_Prg1), S(49, Map49_Chr01),
    S(49, Map49_Chr23), S(49, Map49_Chr4), S(49, Map49_Chr5), S(49, Map49_Chr6),
    S(49, Map49_Chr7), S(49, Map49_IRQ_Enable), S(49, Map49_IRQ_Cnt), S(49, Map49_IRQ_Latch),
    S(50, Map50_IRQ_Enable),
    S(51, Map51_Mode), S(51, Map51_Bank),
    S(57, Map57_Reg),
    S(64, Map64_Cmd), S(64, Map64_Prg), S(64, Map64_Chr),
    S(65, Map65_IRQ_Enable), S(65, Map65_IRQ_Cnt), S(65, Map65_IRQ_Latch),
    S(67, Map67_IRQ_Enable), S(67, Map67_IRQ_Cnt), S(67, Map67_IRQ_Latch),
    S(68, Map68_Regs),
    S(69, Map69_IRQ_Enable), S(69, Map69_IRQ_Cnt), S(69, Map69_Regs),
    S(73, Map73_IRQ_Enable), S(73, Map73_IRQ_Cnt),
    S(74, Map74_Regs), S(74, Map74_Rom_Bank), S(74, Map74_Prg0), S(74, Map74_Prg1),
    S(74, Map74_Chr01), S(74, Map74_Chr23), S(74, Map74_Chr4), S(74, Map74_Chr5),
    S(74, Map74_Chr6), S(74, Map74_Chr7), S(74, Map74_IRQ_Enable), S(74, Map74_IRQ_Cnt),
    S(74, Map74_IRQ_Latch), S(74, Map74_IRQ_Request), S(74, Map74_IRQ_Present),
    S(74, Map74_IRQ_Present_Vbl),
    S(75, Map75_Regs),
    S(76, Map76_Reg),
    S(82, Map82_Regs),
    S(83, Map83_Regs), S(83, Map83_Chr_Bank), S(83, Map83_IRQ_Cnt), S(83, Map83_IRQ_Enabled),
#if !PICO_RP2040
    S(85, Map85_Chr_Ram), S(85, Map85_Regs), S(85, Map85_IRQ_Enable), S(85, Map85_IRQ_Cnt),
    S(85, Map85_IRQ_Latch),
#endif
    S(88, Map88_Regs),
    S(90, Map90_Prg_Reg), S(90, Map90_Chr_Low_Reg), S(90, Map90_Chr_High_Reg),
    S(90, Map90_Nam_Low_Reg), S(90, Map90_Nam_High_Reg), S(90, Map90_Prg_Bank_Size),
    S(90, Map90_Prg_Bank_6000), S(90, Map90_Prg_Bank_E000), S(90, Map90_Chr_Bank_Size),
    S(90, Map90_Mirror_Mode), S(90, Map90_Mirror_Type), S(90, Map90_Value1),
    S(90, Map90_Value2), S(90, Map90_IRQ_Enable), S(90, Map90_IRQ_Cnt), S(90, Map90_IRQ_Xor),
    S(95, Map95_Regs), S(95, Map95_Prg0), S(95, Map95_Prg1), S(95, Map95_Chr01),
    S(95, Map95_Chr23), S(95, Map95_Chr4), S(95, Map95_Chr5), S(95, Map95_Chr6),
    S(95, Map95_Chr7),
    S(96, Map96_Reg),
    S(100, Map100_Reg), S(100, Map100_Prg0), S(100, Map100_Prg1), S(100, Map100_Prg2),
    S(100, Map100_Prg3), S(100, Map100_Chr0), S(100, Map100_Chr1), S(100, Map100_Chr2),
    S(100, Map100_Chr3), S(100, Map100_Chr4), S(100, Map100_Chr5), S(100, Map100_Chr6),
    S(100, Map100_Chr7), S(100, Map100_IRQ_Enable), S(100, Map100_IRQ_Cnt),
    S(100, Map100_IRQ_Latch),
    S(105, Map105_Init_State), S(105, Map105_Write_Count), S(105, Map105_Bits),
    S(105, Map105_Reg), S(105, Map105_IRQ_Enable), S(105, Map105_IRQ_Counter),
    S(109, Map109_Reg), S(109, Map109_Chr0), S(109, Map109_Chr1), S(109, Map109_Chr2),
    S(109, Map109_Chr3), S(109, Map109_Chrmode0), S(109, Map109_Chrmode1),
    S(110, Map110_Reg0), S(110, Map110_Reg1),
    S(112, Map112_Regs), S(112, Map112_Prg0), S(112, Map112_Prg1), S(112, Map112_Chr01),
    S(112, Map112_Chr23), S(112, Map112_Chr4), S(112, Map112_Chr5), S(112, Map112_Chr6),
    S(112, Map112_Chr7), S(112, Map112_IRQ_Enable), S(112, Map112_IRQ_Cnt),
    S(112, Map112_IRQ_Latch),
    S(114, Map114_Regs), S(114, Map114_Prg0), S(114, Map114_Prg1), S(114, Map114_Chr01),
    S(114, Map114_Chr23), S(114, Map114_Chr4), S(114, Map114_Chr5), S(114, Map114_Chr6),
    S(114, Map114_Chr7), S(114, Map114_IRQ_Enable), S(114, Map114_IRQ_Cnt),
    S(114, Map114_IRQ_Latch),
    S(115, Map115_Reg), S(115, Map115_Prg0), S(115, Map115_Prg1), S(115, Map115_Prg2),
    S(115, Map115_Prg3), S(115, Map115_Prg0L), S(115, Map115_Prg1L), S(115, Map115_Chr0),
    S(115, Map115_Chr1), S(115, Map115_Chr2), S(115, Map115_Chr3), S(115, Map115_Chr4),
    S(115, Map115_Chr5), S(115, Map115_Chr6), S(115, Map115_Chr7), S(115, Map115_IRQ_Enable),
    S(115, Map115_IRQ_Counter), S(115, Map115_IRQ_Latch), S(115, Map115_ExPrgSwitch),
    S(115, Map115_ExChrSwitch),
    S(116, Map116_Reg), S(116, Map116_Prg0), S(116, Map116_Prg1), S(116, Map116_Prg2),
    S(116, Map116_Prg3), S(116, Map116_Prg0L), S(116, Map116_Prg1L), S(116, Map116_Chr0),
    S(116, Map116_Chr1), S(116, Map116_Chr2), S(116, Map116_Chr3), S(116, Map116_Chr4),
    S(116, Map116_Chr5), S(116, Map116_Chr6), S(116, Map116_Chr7), S(116, Map116_IRQ_Enable),
    S(116, Map116_IRQ_Counter), S(116, Map116_IRQ_Latch), S(116, Map116_ExPrgSwitch),
    S(116, Map116_ExChrSwitch),
    S(117, Map117_IRQ_Line), S(117, Map117_IRQ_Enable1), S(117, Map117_IRQ_Enable2),
    S(118, Map118_Regs), S(118, Map118_Prg0), S(118, Map118_Prg1), S(118, Map118_Chr0),
    S(118, Map118_Chr1), S(118, Map118_Chr2), S(118, Map118_Chr3), S(118, Map118_Chr4),
    S(118, Map118_Chr5), S(118, Map118_Chr6), S(118, Map118_Chr7), S(118, Map118_IRQ_Enable),
    S(118, Map118_IRQ_Cnt), S(118, Map118_IRQ_Latch),
    S(119, Map119_Reg), S(119, Map119_Prg0), S(119, Map119_Prg1), S(119, Map119_Chr01),
    S(119, Map119_Chr23), S(119, Map119_Chr4), S(119, Map119_Chr5), S(119, Map119_Chr6),
    S(119, Map119_Chr7), S(119, Map119_WeSram), S(119, Map119_IRQ_Enable),
    S(119, Map119_IRQ_Counter), S(119, Map119_IRQ_Latch),
    S(134, Map134_Cmd), S(134, Map134_Prg), S(134, Map134_Chr),
    S(135, Map135_Cmd), S(135, Map135_Chr0l), S(135, Map135_Chr1l), S(135, Map135_Chr0h),
    S(135, Map135_Chr1h), S(135, Map135_Chrch),
    S(153, Map153_Outer), S(153, Map153_Prg), S(153, Map153_IRQ_Enable), S(153, Map153_IRQ_Cnt),
    S(153, Map153_IRQ_Latch),
    S(154, Map154_Reg),
    S(156, Map156_Chr),
    S(160, Map160_IRQ_Enable), S(160, Map160_IRQ_Cnt), S(160, Map160_IRQ_Latch),
    S(160, Map160_Refresh_Type),
    S(182, Map182_Regs), S(182, Map182_IRQ_Enable), S(182, Map182_IRQ_Cnt),
    S(183, Map183_Reg), S(183, Map183_IRQ_Enable), S(183, Map183_IRQ_Counter),
    S(187, Map187_Prg), S(187, Map187_Chr), S(187, Map187_Bank), S(187, Map187_ExtMode),
    S(187, Map187_ChrMode), S(187, Map187_ExtEnable), S(187, Map187_IRQ_Enable),
    S(187, Map187_IRQ_Counter), S(187, Map187_IRQ_Latch), S(187, Map187_IRQ_Occur),
    S(187, Map187_LastWrite),
    S(189, Map189_Regs), S(189, Map189_IRQ_Cnt), S(189, Map189_IRQ_Latch),
    S(189, Map189_IRQ_Enable),
    S(191, Map191_Reg), S(191, Map191_Prg0), S(191, Map191_Prg1), S(191, Map191_Chr0),
    S(191, Map191_Chr1), S(191, Map191_Chr2), S(191, Map191_Chr3), S(191, Map191_Highbank),
    S(206, Map206_Reg),
    S(210, Map210_Type),
    S(226, Map226_Reg),
    S(230, Map230_RomSw),
    S(232, Map232_Regs),
    S(234, Map234_Reg),
    S(236, Map236_Bank), S(236, Map236_Mode),
    S(243, Map243_Regs),
    S(245, Map245_Reg), S(245, Map245_Prg0), S(245, Map245_Prg1), S(245, Map245_Chr01),
    S(245, Map245_Chr23), S(245, Map245_Chr4), S(245, Map245_Chr5), S(245, Map245_Chr6),
    S(245, Map245_Chr7), S(245, Map245_WeSram), S(245, Map245_IRQ_Enable),
    S(245, Map245_IRQ_Counter), S(245, Map245_IRQ_Latch), S(245, Map245_IRQ_Request),
    S(248, Map248_Reg), S(248, Map248_Prg0), S(248, Map248_Prg1), S(248, Map248_Chr01),
    S(248, Map248_Chr23), S(248, Map248_Chr4), S(248, Map248_Chr5), S(248, Map248_Chr6),
    S(248, Map248_Chr7), S(248, Map248_WeSram), S(248, Map248_IRQ_Enable),
    S(248, Map248_IRQ_Counter), S(248, Map248_IRQ_Latch), S(248, Map248_IRQ_Request),
    S(249, Map249_Spdata), S(249, Map249_Reg), S(249, Map249_IRQ_Enable),
    S(249, Map249_IRQ_Counter), S(249, Map249_IRQ_Latch), S(249, Map249_IRQ_Request),
    S(251, Map251_Reg), S(251, Map251_Breg),
    S(252, Map252_Reg), S(252, Map252_IRQ_Enable), S(252, Map252_IRQ_Counter),
    S(252, Map252_IRQ_Latch), S(252, Map252_IRQ_Occur), S(252, Map252_IRQ_Clock),
    S(255, Map255_Reg),
    {0, 0, NULL}};
#undef S

/* The memory a bank may point into.  Its number is in the files: add new ones
 * at the end. */
static bool MapperState_Region(int nRegion, BYTE **ppBase, DWORD *pdwSize)
{
#define R(no, base, size) case no: *ppBase = (base); *pdwSize = (size); return true
  switch (nRegion)
  {
    R(1, ROM, NesHeader.byRomSize * 0x4000);
    R(2, VROM, NesHeader.byVRomSize * 0x2000);
    R(3, PPURAM, PPURAM_SIZE);
    R(4, CHRRAM_Ext, CHRRAM_Ext_Pages * 0x400); /* before DRAM: may be a part of it */
    R(5, DRAM, DRAM_SIZE);
    R(6, SRAM, SRAM_SIZE);
    R(7, Map185_Dummy_Chr_Rom, sizeof(Map185_Dummy_Chr_Rom));
    R(8, Map188_Dummy, sizeof(Map188_Dummy));
#if !PICO_RP2040
    R(9, Map5_Wram, sizeof(Map5_Wram));
    R(10, Map5_Ex_Ram, sizeof(Map5_Ex_Ram));
    R(11, Map5_Ex_Vram, sizeof(Map5_Ex_Vram));
    R(12, Map5_Ex_Nam, sizeof(Map5_Ex_Nam));
    R(13, Map19_Chr_Ram, sizeof(Map19_Chr_Ram));
    R(14, Map85_Chr_Ram, sizeof(Map85_Chr_Ram));
#endif
  }
#undef R
  return false;
}
#define MAPPER_STATE_REGIONS 14

/* A bank pointer as region << 24 | offset (an address is valid only in the
 * firmware that wrote it); 0 - unknown */
DWORD InfoNES_BankToState(const BYTE *pBank)
{
  BYTE *pBase;
  DWORD dwSize;
  for (int n = 1; n <= MAPPER_STATE_REGIONS; ++n)
    if (MapperState_Region(n, &pBase, &dwSize) && dwSize && pBank >= pBase && pBank < pBase + dwSize)
      return ((DWORD)n << 24) | (DWORD)(pBank - pBase);
  return 0;
}

/* pBank, the present one, if the state has no valid bank */
BYTE *InfoNES_BankFromState(DWORD dwState, BYTE *pBank)
{
  BYTE *pBase;
  DWORD dwSize;
  if (MapperState_Region(dwState >> 24, &pBase, &dwSize) && (dwState & 0xffffff) < dwSize)
    return pBase + (dwState & 0xffffff);
  return pBank;
}

/* The mapper number used in MapperStateTable: some share the code */
WORD InfoNES_MapperStateNo()
{
  return MapperNo == 155 ? 1 : MapperNo == 159 ? 16 : MapperNo;
}
