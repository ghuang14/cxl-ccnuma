# def filter_lines(input_file, output_file, keyword):
#     try:
#         with open(input_file, 'r') as infile, open(output_file, 'w') as outfile:
#             for line in infile:
#                 if keyword in line:
#                     outfile.write(line)
#     except FileNotFoundError:
#         print(f"文件 {input_file} 不存在！")
#     except Exception as e:
#         print(f"发生错误: {e}")

# filter_lines('Log-140737474040768.log', 'Log-1.log', '0x6cbbe26')

def filter_lines(input_file, output_file, keyword):
    try:
        with open(input_file, 'r') as infile, open(output_file, 'w') as outfile:
            for line in infile:
                if keyword in line:
                    outfile.write(line)
    except FileNotFoundError:
        print(f"文件 {input_file} 不存在！")
    except Exception as e:
        print(f"发生错误: {e}")

filter_lines('Log-140737474040768.log', 'Log-2.log', '0x1fd890d8729')