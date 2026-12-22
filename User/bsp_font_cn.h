#ifndef BSP_FONT_CN_H
#define BSP_FONT_CN_H

/* 16x16 简体汉字子集 */
#define CN_IN    0
#define CN_MENG  1
#define CN_GU    2
#define CN_MIN   3
#define CN_ZU    4
#define CN_DA    5
#define CN_XUE   6
#define CN_WEN   7
#define CN_QI    8
#define CN_HAO   9

/* 24x24 简体汉字子集（About 信息页） */
#define CN24_IN    0
#define CN24_MENG  1
#define CN24_GU    2
#define CN24_MIN   3
#define CN24_ZU    4
#define CN24_DA    5
#define CN24_XUE   6
#define CN24_WEN   7
#define CN24_QI    8
#define CN24_HAO   9
#define CN24_XING  10
#define CN24_MING  11

void CN_DrawChar(int x, int y, unsigned char idx);
void CN_DrawLine(int x, int y, const unsigned char *idx, unsigned char n);
void CN24_DrawChar(int x, int y, unsigned char idx);
void CN24_DrawLine(int x, int y, const unsigned char *idx, unsigned char n);

#endif
