import os
import re

try:
    import pypdf
except ImportError:
    print("Installing pypdf in container...")
    os.system("pip3 install pypdf")
    import pypdf

pdf_path = "/workspace/requirements/Kritik_Tasarım_Raporu.pdf"
print(f"Reading PDF: {pdf_path}")

reader = pypdf.PdfReader(pdf_path)
print(f"Total Pages: {len(reader.pages)}")

# Keywords to search
keywords = ["boyut", "motor", "uzunluk", "genişlik", "cm", "ağırlık", "merkez", "mesafe", "coor", "konum", "koordinat"]

for i, page in enumerate(reader.pages):
    text = page.extract_text()
    if not text:
        continue
    
    # Check if any keyword matches
    found = []
    for kw in keywords:
        if re.search(r'\b' + kw + r'\b', text, re.IGNORECASE):
            found.append(kw)
            
    if found:
        # Print matching lines/paragraphs
        lines = text.split('\n')
        for line in lines:
            if any(kw in line.lower() for kw in found if kw in ["boyut", "uzunluk", "genişlik", "ağırlık", "merkez", "mesafe", "koordinat"]):
                print(f"[Page {i+1}] {line.strip()}")
