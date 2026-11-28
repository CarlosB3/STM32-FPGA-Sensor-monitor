library IEEE;
use IEEE.STD_LOGIC_1164.ALL;
use IEEE.NUMERIC_STD.ALL;

entity UARTComm is
    Port (
        clk     : in  std_logic;
        uart_rx : in  std_logic;
        led0    : out std_logic;
        led1    : out std_logic;
        led2    : out std_logic;
        led3    : out std_logic
    );
end UARTComm;

architecture Behavioral of UARTComm is

    constant CLK_FREQ   : integer := 125000000;
    constant BAUD_RATE  : integer := 115200;
    constant BIT_TICKS  : integer := CLK_FREQ / BAUD_RATE;
    constant HALF_TICKS : integer := BIT_TICKS / 2;

    -- Heartbeat timeout: 3 seconds at 125 MHz
    constant HEARTBEAT_TIMEOUT_TICKS : integer := CLK_FREQ * 3;

    type rx_state_t is (IDLE, START_CHECK, DATA_BITS, STOP_BIT);
    signal rx_state : rx_state_t := IDLE;

    signal rx_meta : std_logic := '1';
    signal rx_sync : std_logic := '1';

    signal tick_count : integer range 0 to BIT_TICKS := 0;
    signal bit_index  : integer range 0 to 7 := 0;
    signal rx_shift   : std_logic_vector(7 downto 0) := (others => '0');

    -- Current alert states
    signal distance_alert_reg : std_logic := '0';
    signal env_alert_reg      : std_logic := '0';
    signal motion_alert_reg   : std_logic := '0';

    -- Alert history latch
    signal alert_history_reg  : std_logic := '0';

    -- Heartbeat watchdog
    signal heartbeat_counter   : integer range 0 to HEARTBEAT_TIMEOUT_TICKS := 0;
    signal heartbeat_ok_reg    : std_logic := '0';
    signal heartbeat_fault_reg : std_logic := '1';

begin

    -- LED mapping:
    -- led0 = any current alert active
    -- led1 = any alert has occurred since last clear
    -- led2 = STM32 heartbeat OK
    -- led3 = STM32 heartbeat timeout/fault
    led0 <= distance_alert_reg or env_alert_reg or motion_alert_reg;
    led1 <= alert_history_reg;
    led2 <= heartbeat_ok_reg;
    led3 <= heartbeat_fault_reg;

    process(clk)
    begin
        if rising_edge(clk) then

            -- Synchronize asynchronous UART RX to FPGA clock
            rx_meta <= uart_rx;
            rx_sync <= rx_meta;

            -- Heartbeat watchdog counter
            -- If no heartbeat command is received within the timeout window,
            -- flag a communication fault.
            if heartbeat_counter < HEARTBEAT_TIMEOUT_TICKS then
                heartbeat_counter <= heartbeat_counter + 1;
            else
                heartbeat_ok_reg    <= '0';
                heartbeat_fault_reg <= '1';
            end if;

            case rx_state is

                when IDLE =>
                    tick_count <= 0;
                    bit_index  <= 0;

                    -- UART idles high; falling edge indicates start bit
                    if rx_sync = '0' then
                        rx_state <= START_CHECK;
                    end if;

                when START_CHECK =>
                    -- Wait half a bit time and confirm start bit is still low
                    if tick_count = HALF_TICKS - 1 then
                        tick_count <= 0;

                        if rx_sync = '0' then
                            rx_state <= DATA_BITS;
                            bit_index <= 0;
                        else
                            rx_state <= IDLE;
                        end if;
                    else
                        tick_count <= tick_count + 1;
                    end if;

                when DATA_BITS =>
                    -- Sample each bit once per bit period
                    if tick_count = BIT_TICKS - 1 then
                        tick_count <= 0;

                        -- UART sends LSB first
                        rx_shift(bit_index) <= rx_sync;

                        if bit_index = 7 then
                            rx_state <= STOP_BIT;
                        else
                            bit_index <= bit_index + 1;
                        end if;
                    else
                        tick_count <= tick_count + 1;
                    end if;

                when STOP_BIT =>
                    if tick_count = BIT_TICKS - 1 then
                        tick_count <= 0;
                        rx_state <= IDLE;

                        -- Accept byte only if stop bit is high
                        if rx_sync = '1' then
                            case rx_shift is

                                when x"44" =>   -- 'D': distance near
                                    distance_alert_reg <= '1';
                                    alert_history_reg  <= '1';

                                when x"4E" =>   -- 'N': distance normal
                                    distance_alert_reg <= '0';

                                when x"45" =>   -- 'E': environment alert
                                    env_alert_reg     <= '1';
                                    alert_history_reg <= '1';

                                when x"65" =>   -- 'e': environment normal
                                    env_alert_reg <= '0';

                                when x"4D" =>   -- 'M': motion detected
                                    motion_alert_reg  <= '1';
                                    alert_history_reg <= '1';

                                when x"6D" =>   -- 'm': motion normal
                                    motion_alert_reg <= '0';

                                when x"43" =>   -- 'C': clear all alerts and history
                                    distance_alert_reg <= '0';
                                    env_alert_reg      <= '0';
                                    motion_alert_reg   <= '0';
                                    alert_history_reg  <= '0';

                                when x"48" =>   -- 'H': heartbeat from STM32
                                    heartbeat_counter   <= 0;
                                    heartbeat_ok_reg    <= '1';
                                    heartbeat_fault_reg <= '0';

                                when others =>
                                    null;

                            end case;
                        end if;

                    else
                        tick_count <= tick_count + 1;
                    end if;

            end case;
        end if;
    end process;

end Behavioral;