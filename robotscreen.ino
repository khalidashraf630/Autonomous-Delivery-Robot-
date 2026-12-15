#include <TouchScreen.h>
#include <LCDWIKI_GUI.h>
#include <LCDWIKI_KBV.h>

// LCD configuration
LCDWIKI_KBV my_lcd(240, 320, A3, A2, A1, A0, A4);

// Colors
#define BLACK       0x0000
#define BLUE        0x001F
#define WHITE       0xFFFF
#define CYAN        0x07FF
#define DARKGREY    0x7BEF
#define GREENYELLOW 0xAFE5

// Keypad settings
#define BUTTON_R 25

// Touch pins
#define YP A3
#define XM A2
#define YM 9
#define XP 8

// Touch calibration
#define TS_MINX 124
#define TS_MAXX 906
#define TS_MINY 83
#define TS_MAXY 893

#define MINPRESSURE 10
#define MAXPRESSURE 1000

TouchScreen ts = TouchScreen(XP, YP, XM, YM, 300);

// Button information
typedef struct
{
    uint8_t button_name[2];
    uint16_t button_x;
    uint16_t button_y;
} button_info;

// Nine number buttons
button_info buttons[9] =
{
    {"1", 60, 155},
    {"2", 120, 155},
    {"3", 180, 155},

    {"4", 60, 215},
    {"5", 120, 215},
    {"6", 180, 215},

    {"7", 60, 275},
    {"8", 120, 275},
    {"9", 180, 275}
};

// Selected table number
String tableNumber = "";

// Display text
void show_string(uint8_t *str, int16_t x, int16_t y,
                 uint8_t size, uint16_t textColor,
                 uint16_t backgroundColor)
{
    my_lcd.Set_Text_Mode(1);
    my_lcd.Set_Text_Size(size);
    my_lcd.Set_Text_colour(textColor);
    my_lcd.Set_Text_Back_colour(backgroundColor);
    my_lcd.Print_String(str, x, y);
}

// Check if touch is inside a button
boolean is_pressed(int16_t x1, int16_t y1,
                   int16_t x2, int16_t y2,
                   int16_t px, int16_t py)
{
    return (px > x1 && px < x2 &&
            py > y1 && py < y2);
}

// Draw keypad
void show_menu()
{
    for (int i = 0; i < 9; i++)
    {
        my_lcd.Set_Draw_color(CYAN);

        my_lcd.Fill_Circle(
            buttons[i].button_x,
            buttons[i].button_y,
            BUTTON_R
        );

        show_string(
            buttons[i].button_name,
            buttons[i].button_x - 9,
            buttons[i].button_y - 12,
            3,
            BLACK,
            CYAN
        );
    }
}

// Draw number display box
void draw_number_box()
{
    my_lcd.Set_Draw_color(WHITE);
    my_lcd.Draw_Rectangle(20, 65, 220, 110);

    my_lcd.Set_Draw_color(BLUE);
    my_lcd.Fill_Rectangle(22, 67, 218, 108);
}

// Update selected table number
void update_table_number()
{
    draw_number_box();

    char displayText[2];

    tableNumber.toCharArray(displayText, sizeof(displayText));

    my_lcd.Set_Text_Mode(1);
    my_lcd.Set_Text_Size(3);
    my_lcd.Set_Text_colour(GREENYELLOW);
    my_lcd.Set_Text_Back_colour(BLUE);

    my_lcd.Print_String(displayText, 85, 77);
}

// Draw CLEAR button
void draw_clear_button()
{
    my_lcd.Set_Draw_color(CYAN);
    my_lcd.Fill_Rectangle(75, 305, 165, 315);

    my_lcd.Set_Text_Size(1);
    my_lcd.Set_Text_colour(BLACK);
    my_lcd.Set_Text_Back_colour(CYAN);

    my_lcd.Print_String("CLEAR", 105, 307);
}

// Setup
void setup()
{
    Serial.begin(9600);

    my_lcd.Init_LCD();
    my_lcd.Fill_Screen(BLUE);

    // Heading
    my_lcd.Set_Text_Size(2);
    my_lcd.Set_Text_colour(WHITE);
    my_lcd.Set_Text_Back_colour(BLUE);

    my_lcd.Print_String("TABLE NUMBER:", 35, 20);

    // Number display
    draw_number_box();
    update_table_number();

    // Draw keypad
    show_menu();

    // Draw CLEAR button
    draw_clear_button();
}

// Main loop
void loop()
{
    digitalWrite(13, HIGH);

    TSPoint p = ts.getPoint();

    digitalWrite(13, LOW);

    // Restore touchscreen pins
    pinMode(XM, OUTPUT);
    pinMode(YP, OUTPUT);

    if (p.z > MINPRESSURE && p.z < MAXPRESSURE)
    {
        p.x = map(p.x, TS_MINX, TS_MAXX,
                  0, my_lcd.Get_Display_Width());

        p.y = map(p.y, TS_MINY, TS_MAXY,
                  0, my_lcd.Get_Display_Height());

        // Check number buttons
        for (int i = 0; i < 9; i++)
        {
            if (is_pressed(
                buttons[i].button_x - BUTTON_R,
                buttons[i].button_y - BUTTON_R,
                buttons[i].button_x + BUTTON_R,
                buttons[i].button_y + BUTTON_R,
                p.x, p.y))
            {
                // Button animation
                my_lcd.Set_Draw_color(DARKGREY);

                my_lcd.Fill_Circle(
                    buttons[i].button_x,
                    buttons[i].button_y,
                    BUTTON_R
                );

                delay(100);

                // Restore button
                my_lcd.Set_Draw_color(CYAN);

                my_lcd.Fill_Circle(
                    buttons[i].button_x,
                    buttons[i].button_y,
                    BUTTON_R
                );

                show_string(
                    buttons[i].button_name,
                    buttons[i].button_x - 9,
                    buttons[i].button_y - 12,
                    3,
                    BLACK,
                    CYAN
                );

                // Replace previous selection
                tableNumber = (char)buttons[i].button_name[0];

                update_table_number();

                // Send selection to ROS
                Serial.print("T:");
                Serial.println(tableNumber);

                // Wait for finger release
                while (ts.getPoint().z > MINPRESSURE)
                {
                    delay(10);
                }

                return;
            }
        }

        // Check CLEAR button
        if (is_pressed(75, 305, 165, 315, p.x, p.y))
        {
            tableNumber = "";

            update_table_number();

            // Tell ROS the selection was cleared
            Serial.println("T:CLEAR");

            // Wait for finger release
            while (ts.getPoint().z > MINPRESSURE)
            {
                delay(10);
            }
        }
    }
}