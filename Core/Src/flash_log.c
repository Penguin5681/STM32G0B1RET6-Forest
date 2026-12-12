#include "flash_log.h"
#include <string.h>
#define DATA_BASE_SECTOR 0U
#define META_SECTOR_A 2046U
#define META_SECTOR_B 2047U
#define SECTOR_HEADER_SIZE 16U
#define SLOT_BASE SECTOR_HEADER_SIZE
#define META_ENTRY_SIZE 40U
#define META_ENTRIES_PER_SECTOR 102U
#define REC_STATE_OFFSET 39U
#define REC_PENDING 0x7FU
#define REC_SENT 0x3FU
static uint16_t crc16(const uint8_t *p,uint16_t n){uint16_t c=0xFFFFU;for(uint16_t i=0;i<n;i++){c^=(uint16_t)p[i]<<8;for(uint8_t b=0;b<8;b++)c=(c&0x8000U)?(uint16_t)((c<<1)^0x1021U):(uint16_t)(c<<1);}return c;}
static uint32_t data_addr(uint16_t sec,uint8_t slot){return (uint32_t)sec*W25Q64_SECTOR_SIZE+SLOT_BASE+(uint32_t)slot*FLASH_LOG_RECORD_SIZE;}
static uint32_t sector_addr(uint16_t sec){return (uint32_t)sec*W25Q64_SECTOR_SIZE;}
static void put16(uint8_t*p,uint16_t v){p[0]=(uint8_t)v;p[1]=(uint8_t)(v>>8);}static void put32(uint8_t*p,uint32_t v){p[0]=(uint8_t)v;p[1]=(uint8_t)(v>>8);p[2]=(uint8_t)(v>>16);p[3]=(uint8_t)(v>>24);}static uint16_t get16(const uint8_t*p){return (uint16_t)(p[0]|((uint16_t)p[1]<<8));}static uint32_t get32(const uint8_t*p){return (uint32_t)p[0]|((uint32_t)p[1]<<8)|((uint32_t)p[2]<<16)|((uint32_t)p[3]<<24);}
static uint8_t cursor_equal(const FlashLog_t*l){return (uint8_t)(l->read_sector==l->write_sector&&l->read_slot==l->write_slot);}
static void advance_cursor(uint16_t *sec,uint8_t *slot){(*slot)++;if(*slot>=FLASH_LOG_RECORDS_PER_SECTOR){*slot=0U;*sec=(uint16_t)((*sec+1U)%FLASH_LOG_DATA_SECTORS);}}
static HAL_StatusTypeDef write_sector_header(FlashLog_t*l,uint16_t sec,uint32_t gen){uint8_t h[16];memset(h,0xFF,sizeof(h));memcpy(h,"FND1",4);put32(&h[4],gen);put16(&h[8],crc16(h,8));h[10]=0x7FU;HAL_StatusTypeDef s=W25Q64_Program(&l->flash,sector_addr(sec),h,10U);if(s==HAL_OK)s=W25Q64_Program(&l->flash,sector_addr(sec)+10U,&h[10],1U);return s;}
static uint8_t valid_record(const uint8_t*r){return (uint8_t)(r[0]=='F'&&r[1]=='R'&&r[2]==1U&&(r[REC_STATE_OFFSET]==REC_PENDING||r[REC_STATE_OFFSET]==REC_SENT)&&get16(&r[36])==crc16(r,36U));}
static HAL_StatusTypeDef write_meta(FlashLog_t*l){uint8_t e[META_ENTRY_SIZE],erased=0;uint32_t a;HAL_StatusTypeDef s;memset(e,0xFF,sizeof(e));memcpy(e,"FNM1",4);e[4]=1U;put16(&e[6],l->write_sector);e[8]=l->write_slot;put16(&e[9],l->read_sector);e[11]=l->read_slot;put32(&e[12],l->next_sequence);put32(&e[16],++l->metadata_generation);put32(&e[20],l->write_generation);put32(&e[24],l->records_written);put32(&e[28],l->records_marked_sent);put16(&e[32],crc16(e,32U));e[39]=0x7FU;
    if(l->metadata_slot>=META_ENTRIES_PER_SECTOR){l->metadata_sector=(l->metadata_sector==META_SECTOR_A)?META_SECTOR_B:META_SECTOR_A;s=W25Q64_EraseSector(&l->flash,sector_addr(l->metadata_sector));if(s!=HAL_OK)return s;l->metadata_slot=0U;}
    a=sector_addr(l->metadata_sector)+(uint32_t)l->metadata_slot*META_ENTRY_SIZE;
    s=W25Q64_IsErased(&l->flash,a,META_ENTRY_SIZE,&erased);if(s!=HAL_OK)return s;
    if(!erased){l->metadata_slot=META_ENTRIES_PER_SECTOR;return write_meta(l);}
    s=W25Q64_Program(&l->flash,a,e,39U);if(s==HAL_OK)s=W25Q64_Program(&l->flash,a+39U,&e[39],1U);
    if(s==HAL_OK)l->metadata_slot++;
    return s;
}
HAL_StatusTypeDef FlashLog_Checkpoint(FlashLog_t*l){if(!l||!l->initialized)return HAL_ERROR;HAL_StatusTypeDef s=write_meta(l);if(s==HAL_OK)l->checkpoint_counter=0U;return s;}
static HAL_StatusTypeDef recover_forward_write(FlashLog_t*l){uint8_t r[FLASH_LOG_RECORD_SIZE],allff,h[16];uint16_t sec=l->write_sector;uint8_t slot=l->write_slot;uint32_t loops=0U;HAL_StatusTypeDef st=W25Q64_Read(&l->flash,sector_addr(sec),h,sizeof(h));if(st!=HAL_OK)return st;if(memcmp(h,"FND1",4)!=0||get16(&h[8])!=crc16(h,8U)||h[10]!=0x7FU||get32(&h[4])!=l->write_generation)return HAL_OK;while(loops<FLASH_LOG_RECORDS_PER_SECTOR&&slot<FLASH_LOG_RECORDS_PER_SECTOR){st=W25Q64_Read(&l->flash,data_addr(sec,slot),r,sizeof(r));if(st!=HAL_OK)return st;allff=1U;for(uint8_t i=0;i<FLASH_LOG_RECORD_SIZE;i++)if(r[i]!=0xFFU){allff=0U;break;}if(allff)break;if(valid_record(r)){uint32_t seq=get32(&r[4]);if(seq>=l->next_sequence)l->next_sequence=seq+1U;l->records_written++;}uint16_t oldsec=sec;advance_cursor(&sec,&slot);loops++;if(sec!=oldsec){l->write_generation++;break;}}l->write_sector=sec;l->write_slot=slot;return HAL_OK;}
static HAL_StatusTypeDef recover_read_forward(FlashLog_t*l){uint8_t r[FLASH_LOG_RECORD_SIZE];uint32_t guard=0U;while(!cursor_equal(l)&&guard<(FLASH_LOG_DATA_SECTORS*FLASH_LOG_RECORDS_PER_SECTOR)){HAL_StatusTypeDef st=W25Q64_Read(&l->flash,data_addr(l->read_sector,l->read_slot),r,sizeof(r));if(st!=HAL_OK)return st;if(valid_record(r)&&r[REC_STATE_OFFSET]==REC_PENDING)break;if(valid_record(r)&&r[REC_STATE_OFFSET]==REC_SENT)l->records_marked_sent++;advance_cursor(&l->read_sector,&l->read_slot);guard++;}return HAL_OK;}
static HAL_StatusTypeDef read_meta(FlashLog_t*l,uint8_t *found){uint8_t e[META_ENTRY_SIZE];uint32_t bestgen=0U;uint16_t bestsec=0U,bestslot=0U;uint8_t have=0U;for(uint8_t si=0U;si<2U;si++){uint16_t sec=(si==0U)?META_SECTOR_A:META_SECTOR_B;for(uint16_t sl=0U;sl<META_ENTRIES_PER_SECTOR;sl++){HAL_StatusTypeDef st=W25Q64_Read(&l->flash,sector_addr(sec)+(uint32_t)sl*META_ENTRY_SIZE,e,META_ENTRY_SIZE);if(st!=HAL_OK)return st;if(e[0]=='F'&&e[1]=='N'&&e[2]=='M'&&e[3]=='1'&&e[4]==1U&&e[39]==0x7FU&&get16(&e[32])==crc16(e,32U)){uint32_t g=get32(&e[16]);if(!have||(int32_t)(g-bestgen)>0){have=1U;bestgen=g;bestsec=sec;bestslot=sl;l->write_sector=get16(&e[6]);l->write_slot=e[8];l->read_sector=get16(&e[9]);l->read_slot=e[11];l->next_sequence=get32(&e[12]);l->write_generation=get32(&e[20]);l->records_written=get32(&e[24]);l->records_marked_sent=get32(&e[28]);l->metadata_generation=g;}}}}
    if(!have){*found=0U;return HAL_OK;}*found=1U;l->metadata_sector=bestsec;l->metadata_slot=(uint16_t)(bestslot+1U);return HAL_OK;}
HAL_StatusTypeDef FlashLog_Init(FlashLog_t*l,SPI_HandleTypeDef*spi,GPIO_TypeDef*port,uint16_t pin)
{
    uint8_t meta=0U,blank=0U,h[16];
    HAL_StatusTypeDef s;
    if(!l)return HAL_ERROR;

    memset(l,0,sizeof(*l));
    l->init_stage=FLASH_LOG_INIT_STAGE_RESET;
    l->init_failure_reason=FLASH_LOG_INIT_FAIL_NONE;
    l->init_last_status=HAL_ERROR;

    s=W25Q64_Init(&l->flash,spi,port,pin);
    l->init_last_status=s;
    if(s!=HAL_OK){l->init_failure_reason=FLASH_LOG_INIT_FAIL_FLASH_DRIVER;return s;}
    l->init_stage=FLASH_LOG_INIT_STAGE_FLASH_READY;

    s=read_meta(l,&meta);
    l->init_last_status=s;
    if(s!=HAL_OK){l->init_failure_reason=FLASH_LOG_INIT_FAIL_METADATA_SCAN;return s;}
    l->init_metadata_found=meta;
    l->init_stage=FLASH_LOG_INIT_STAGE_METADATA_SCANNED;

    if(!meta)
    {
        s=W25Q64_IsErased(&l->flash,sector_addr(0U),W25Q64_SECTOR_SIZE,&blank);
        l->init_last_status=s;
        if(s!=HAL_OK){l->init_failure_reason=FLASH_LOG_INIT_FAIL_SECTOR0_SCAN;return s;}
        l->init_sector0_erased=blank;
        l->init_stage=FLASH_LOG_INIT_STAGE_SECTOR0_SCANNED;
        if(!blank){l->init_failure_reason=FLASH_LOG_INIT_FAIL_SECTOR0_NOT_ERASED;return HAL_ERROR;}

        l->write_sector=0U;
        l->read_sector=0U;
        l->write_slot=0U;
        l->read_slot=0U;
        l->next_sequence=1U;
        l->write_generation=1U;
        l->metadata_sector=META_SECTOR_A;
        l->metadata_slot=0U;

        s=write_sector_header(l,0U,l->write_generation);
        l->init_last_status=s;
        if(s!=HAL_OK){l->init_failure_reason=FLASH_LOG_INIT_FAIL_SECTOR_HEADER_WRITE;return s;}
        l->init_stage=FLASH_LOG_INIT_STAGE_SECTOR_HEADER_WRITTEN;

        l->metadata_generation=0U;
        s=write_meta(l);
        l->init_last_status=s;
        if(s!=HAL_OK){l->init_failure_reason=FLASH_LOG_INIT_FAIL_INITIAL_METADATA_WRITE;return s;}
        l->init_stage=FLASH_LOG_INIT_STAGE_METADATA_WRITTEN;
    }
    else
    {
        if(l->write_sector>=FLASH_LOG_DATA_SECTORS||l->read_sector>=FLASH_LOG_DATA_SECTORS||l->write_slot>FLASH_LOG_RECORDS_PER_SECTOR||l->read_slot>=FLASH_LOG_RECORDS_PER_SECTOR||l->write_generation==0U)
        {
            l->init_last_status=HAL_ERROR;
            l->init_failure_reason=FLASH_LOG_INIT_FAIL_METADATA_STATE;
            return HAL_ERROR;
        }
        s=recover_forward_write(l);
        l->init_last_status=s;
        if(s!=HAL_OK){l->init_failure_reason=FLASH_LOG_INIT_FAIL_RECOVER_WRITE;return s;}
        s=recover_read_forward(l);
        l->init_last_status=s;
        if(s!=HAL_OK){l->init_failure_reason=FLASH_LOG_INIT_FAIL_RECOVER_READ;return s;}
        if(l->write_slot>0U)
        {
            s=W25Q64_Read(&l->flash,sector_addr(l->write_sector),h,sizeof(h));
            l->init_last_status=s;
            if(s!=HAL_OK){l->init_failure_reason=FLASH_LOG_INIT_FAIL_CURRENT_HEADER_READ;return s;}
            if(!(memcmp(h,"FND1",4)==0&&get16(&h[8])==crc16(h,8U)&&h[10]==0x7FU&&get32(&h[4])==l->write_generation))
            {
                l->init_last_status=HAL_ERROR;
                l->init_failure_reason=FLASH_LOG_INIT_FAIL_CURRENT_HEADER_INVALID;
                return HAL_ERROR;
            }
        }
        s=write_meta(l);
        l->init_last_status=s;
        if(s!=HAL_OK){l->init_failure_reason=FLASH_LOG_INIT_FAIL_RECOVERY_CHECKPOINT;return s;}
        l->init_stage=FLASH_LOG_INIT_STAGE_RECOVERY_COMPLETE;
    }

    l->initialized=1U;
    l->init_stage=FLASH_LOG_INIT_STAGE_READY;
    l->init_last_status=HAL_OK;
    return HAL_OK;
}
static int16_t to_centi(float v){if(v>327.67f)v=327.67f;if(v< -327.68f)v=-327.68f;return (int16_t)(v*100.0f);}
static uint16_t to_u16_scaled(float v,float scale){if(v<0.0f)v=0.0f;if(v>65535.0f/scale)v=65535.0f/scale;return (uint16_t)(v*scale);}
static HAL_StatusTypeDef prepare_current_sector(FlashLog_t*l){uint8_t h[16];uint16_t previous=(uint16_t)((l->write_sector+FLASH_LOG_DATA_SECTORS-1U)%FLASH_LOG_DATA_SECTORS);HAL_StatusTypeDef s=W25Q64_Read(&l->flash,sector_addr(previous),h,16U);if(s!=HAL_OK)return s;if(memcmp(h,"FND1",4)!=0||get16(&h[8])!=crc16(h,8U)||h[10]!=0x7FU)return HAL_ERROR;uint32_t expected=get32(&h[4])+1U;if(expected!=l->write_generation)return HAL_ERROR;if(l->write_sector==l->read_sector&&!cursor_equal(l)){l->queue_full=1U;return HAL_BUSY;}s=W25Q64_EraseSector(&l->flash,sector_addr(l->write_sector));if(s!=HAL_OK)return s;s=write_sector_header(l,l->write_sector,l->write_generation);if(s!=HAL_OK)return s;l->queue_full=0U;return FlashLog_Checkpoint(l);}
static HAL_StatusTypeDef ensure_write_sector(FlashLog_t*l){uint8_t h[16];HAL_StatusTypeDef s=W25Q64_Read(&l->flash,sector_addr(l->write_sector),h,16U);if(s!=HAL_OK)return s;if(memcmp(h,"FND1",4)==0&&get16(&h[8])==crc16(h,8U)&&h[10]==0x7FU&&get32(&h[4])==l->write_generation)return HAL_OK;return prepare_current_sector(l);}
HAL_StatusTypeDef FlashLog_AppendSnapshot(FlashLog_t*l,const SensorSnapshot_t*snap,uint32_t*outseq){uint8_t r[40],state=REC_PENDING;uint32_t addr;HAL_StatusTypeDef st;if(!l||!l->initialized||!snap)return HAL_ERROR;if(l->write_slot>=FLASH_LOG_RECORDS_PER_SECTOR)return HAL_ERROR;
    /* Keep one physical slot empty so read==write unambiguously means empty,
       never a full ring. */
    uint16_t next_sector=l->write_sector; uint8_t next_slot=l->write_slot;
    advance_cursor(&next_sector,&next_slot);
    if(next_sector==l->read_sector && next_slot==l->read_slot){l->queue_full=1U;return HAL_BUSY;}
    if(l->write_slot==0U){st=ensure_write_sector(l);if(st!=HAL_OK)return st;}
    memset(r,0xFF,sizeof(r));r[0]='F';r[1]='R';r[2]=1U;r[3]=(uint8_t)((snap->bmp_valid?1U:0U)|(snap->dht_valid?2U:0U)|(snap->mq135_valid?4U:0U)|(snap->mq135.preheat_complete?8U:0U));put32(&r[4],l->next_sequence);put32(&r[8],snap->timestamp_ms);put16(&r[12],(uint16_t)to_centi(snap->bmp.temperature_c));put32(&r[14],(uint32_t)(snap->bmp.pressure_pa<0?0.0f:snap->bmp.pressure_pa));put16(&r[18],(uint16_t)to_centi(snap->dht.temperature_c));put16(&r[20],to_u16_scaled(snap->dht.humidity_percent,100.0f));put16(&r[22],snap->mq135.raw_average);put16(&r[24],to_u16_scaled(snap->mq135.adc_voltage_v,1000.0f));put16(&r[26],to_u16_scaled(snap->mq135.module_output_voltage_v,1000.0f));put32(&r[28],snap->mq135.warmup_elapsed_ms/1000U);put32(&r[32],snap->sequence);put16(&r[36],crc16(r,36U));r[38]=0xFFU;r[39]=0xFFU;addr=data_addr(l->write_sector,l->write_slot);st=W25Q64_Program(&l->flash,addr,r,39U);if(st!=HAL_OK)return st;st=W25Q64_Program(&l->flash,addr+REC_STATE_OFFSET,&state,1U);if(st!=HAL_OK)return st;if(outseq)*outseq=l->next_sequence;l->next_sequence++;l->records_written++;uint16_t old_write_sector=l->write_sector;advance_cursor(&l->write_sector,&l->write_slot);l->queue_full=0U;if(l->write_sector!=old_write_sector){l->write_generation++;st=FlashLog_Checkpoint(l);if(st!=HAL_OK)return st;}else if(++l->checkpoint_counter>=8U){st=FlashLog_Checkpoint(l);if(st!=HAL_OK)return st;}return HAL_OK;}
uint8_t FlashLog_HasPending(FlashLog_t*l){if(!l||!l->initialized)return 0U;return (uint8_t)!cursor_equal(l);}
HAL_StatusTypeDef FlashLog_PeekNext(FlashLog_t*l,uint8_t record[40],uint32_t*seq){if(!l||!l->initialized||!record)return HAL_ERROR;if(cursor_equal(l))return HAL_BUSY;HAL_StatusTypeDef s=W25Q64_Read(&l->flash,data_addr(l->read_sector,l->read_slot),record,40U);if(s!=HAL_OK)return s;if(!valid_record(record))return HAL_ERROR;if(record[39]!=REC_PENDING)return HAL_ERROR;if(seq)*seq=get32(&record[4]);return HAL_OK;}
HAL_StatusTypeDef FlashLog_MarkNextSent(FlashLog_t*l){uint8_t state=REC_SENT,r[40];HAL_StatusTypeDef s;if(!l||!l->initialized||cursor_equal(l))return HAL_ERROR;s=W25Q64_Read(&l->flash,data_addr(l->read_sector,l->read_slot),r,40U);if(s!=HAL_OK)return s;if(!valid_record(r)||r[39]!=REC_PENDING)return HAL_ERROR;s=W25Q64_Program(&l->flash,data_addr(l->read_sector,l->read_slot)+39U,&state,1U);if(s!=HAL_OK)return s;l->records_marked_sent++;l->queue_full=0U;uint16_t old_read_sector=l->read_sector;advance_cursor(&l->read_sector,&l->read_slot);if(l->read_sector!=old_read_sector)return FlashLog_Checkpoint(l);if(++l->checkpoint_counter>=8U)return FlashLog_Checkpoint(l);return HAL_OK;}
