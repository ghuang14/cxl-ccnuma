def filter_lines(input_file, output_file, keyword):
    """
    从输入文件中读取每一行，如果行中包含指定字符串，则写入到输出文件中。
    
    参数:
        input_file (str): 输入文件路径
        output_file (str): 输出文件路径
        keyword (str): 要匹配的字符串
    """
    try:
        with open(input_file, 'r') as infile, open(output_file, 'w') as outfile:
            for line in infile:
                if keyword in line:
                    outfile.write(line)
    except FileNotFoundError:
        print(f"文件 {input_file} 不存在！")
    except Exception as e:
        print(f"发生错误: {e}")

filter_lines('Log-140737474044864.log', 'Log.log', '0x7fbdf83ce0')